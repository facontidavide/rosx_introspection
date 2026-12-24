#include "walk_plan.hpp"

#include <algorithm>
#include <limits>

namespace RosMsgParser {

namespace {

const ROSMessage* findMessage(const ROSType& type, const RosMessageLibrary& library) {
  const auto it = library.find(type);
  return it == library.end() ? nullptr : it->second.get();
}

bool hasKey(const ROSMessage& msg) {
  const auto is_key = [](const ROSField& field) { return field.isKey() && !field.isConstant(); };
  return std::any_of(msg.fields().begin(), msg.fields().end(), is_key);
}

size_t nodesCount(const ROSMessage& msg) {
  const auto has_node = [](const ROSField& field) { return !field.isConstant(); };
  return std::count_if(msg.fields().begin(), msg.fields().end(), has_node);
}

WalkOp::Kind valueKind(const ROSField& field) {
  if (field.getEnum()) {
    return WalkOp::ENUM;
  }
  if (field.getUnion()) {
    return WalkOp::UNION;
  }
  switch (field.type().typeID()) {
    case STRING:
      return WalkOp::STRING_VALUE;
    case TIME:
    case DURATION:
      return WalkOp::TIME_VALUE;
    case OTHER:
      return WalkOp::STRUCT;
    default:
      return WalkOp::VALUES;
  }
}

}  // namespace

WalkPlan::WalkPlan(const MessageSchema& schema) : _library(schema.msg_library) {
  const FieldTreeNode* node = schema.field_tree.croot();
  if (const ROSMessage* msg = findMessage(node->value()->type(), _library)) {
    WalkProgram& program = _programs.emplace_back();
    addStruct(*msg, node, program);
    _root = &program;
  }
}

/// `node` is nullptr if the values can't reach the writer.
void WalkPlan::addStruct(const ROSMessage& msg, const FieldTreeNode* node, WalkProgram& out) {
  uint32_t keys = 0;
  for (const ROSField& field : msg.fields()) {
    if (!field.isKey() || field.isConstant()) {
      continue;
    }
    const WalkOp::Kind kind = valueKind(field);
    if (kind == WalkOp::STRUCT || kind == WalkOp::UNION) {
      continue;
    }
    WalkOp op;
    op.kind = WalkOp::KEY;
    op.field = &field;
    op.type = field.type().typeID();
    out.push_back(op);
    keys++;
  }

  size_t child = 0;
  for (const ROSField& field : msg.fields()) {
    if (field.isConstant()) {
      continue;
    }
    const FieldTreeNode* field_node = node ? node->child(child) : nullptr;
    child++;
    if (field.isKey()) {
      continue;
    }
    if (!field.isOptional()) {
      addField(field, field_node, out);
      continue;
    }
    WalkOp op;
    op.kind = WalkOp::OPTIONAL;
    const size_t position = out.size();
    out.push_back(op);
    addField(field, field_node, out);
    out[position].count = static_cast<uint32_t>(out.size() - position - 1);
  }

  if (keys) {
    WalkOp op;
    op.kind = WalkOp::FORGET_KEYS;
    op.count = keys;
    out.push_back(op);
  }
}

void WalkPlan::addField(const ROSField& field, const FieldTreeNode* node, WalkProgram& out) {
  WalkOp op;
  op.field = &field;
  op.node = node;
  op.kind = valueKind(field);
  op.type = field.type().typeID() == BYTE ? UINT8 : field.type().typeID();
  op.width = static_cast<uint8_t>(std::max(0, builtinSize(op.type)));

  if (op.kind == WalkOp::UNION) {
    const DiscriminatedUnion& definition = *field.getUnion();
    for (const auto& [value, union_case] : definition.cases) {
      addUnionCase(union_case);
    }
    if (definition.default_case) {
      addUnionCase(*definition.default_case);
    }
  }

  if (field.isArray() || field.arraySize() != 1) {
    op.element = op.kind;
    op.kind = WalkOp::ARRAY;
    op.array_size = field.arraySize();
    op.push_index = field.isArray();
    if (op.element == WalkOp::STRUCT) {
      op.body = bodyOf(field, node, op.has_nodes);
      const ROSMessage* msg = findMessage(field.type(), _library);
      op.push_index = op.push_index && !(msg && hasKey(*msg));
    }
    const PackedElement element = packedElement(field);
    op.packed_width = element.width;
    op.packed_size = element.size;
    out.push_back(op);
    return;
  }

  if (op.kind == WalkOp::STRUCT) {
    const ROSMessage* msg = findMessage(field.type(), _library);
    if (!msg || !node || node->children().size() < nodesCount(*msg)) {
      op.body = bodyOf(field, node, op.has_nodes);
      out.push_back(op);
      return;
    }
    op.kind = WalkOp::BEGIN;
    const size_t position = out.size();
    out.push_back(op);
    addStruct(*msg, node, out);
    op.kind = WalkOp::END;
    out.push_back(op);
    out[position].count = static_cast<uint32_t>(out.size() - position - 1);
    return;
  }

  if (op.kind == WalkOp::VALUES && !out.empty() && !field.isOptional()) {
    // A value next to others of its type is read with them. Not an optional member, that may be absent.
    WalkOp& last = out.back();
    if (last.kind == WalkOp::VALUES && last.field->type().typeID() == field.type().typeID() &&
        !last.field->isOptional() && (node ? last.node + last.count == node : !last.node)) {
      last.count++;
      return;
    }
  }
  out.push_back(op);
}

WalkPlan::PackedElement WalkPlan::packedElement(const ROSField& field) {
  if (field.isOptional() || field.isKey() || field.getEnum() || field.getUnion()) {
    return {};
  }
  const BuiltinType type = field.type().typeID();
  if (type == STRING || type == TIME || type == DURATION) {  // the last two are pairs of 4-byte words
    return {};
  }
  if (type != OTHER) {
    const auto width = static_cast<uint32_t>(builtinSize(type));
    return {width, width};
  }

  const ROSMessage* msg = findMessage(field.type(), _library);
  if (!msg) {
    return {};
  }
  // "Not packed" until it is known: it is also the answer for a struct that contains itself.
  const auto [it, is_new] = _packed.try_emplace(msg);
  if (!is_new) {
    return it->second;
  }
  PackedElement out;
  for (const ROSField& member : msg->fields()) {
    if (member.isConstant()) {
      continue;
    }
    const int count = member.arraySize();
    const PackedElement element = (count > 0) ? packedElement(member) : PackedElement{};
    if (element.width == 0 || (out.width != 0 && out.width != element.width)) {
      return {};
    }
    out.width = element.width;
    out.size += element.size * static_cast<uint64_t>(count);  // two 31-bit factors
    if (out.size > static_cast<uint64_t>(std::numeric_limits<int32_t>::max())) {
      return {};
    }
  }
  return _packed[msg] = out;  // not `it`: the members may have added others
}

const WalkProgram* WalkPlan::bodyOf(const ROSField& field, const FieldTreeNode* node, bool& has_nodes) {
  const ROSMessage* msg = findMessage(field.type(), _library);
  has_nodes = msg && node && node->children().size() >= nodesCount(*msg);
  if (!msg) {
    return nullptr;
  }
  if (!has_nodes) {
    return programWithoutNodes(*msg);
  }
  WalkProgram& program = _programs.emplace_back();
  addStruct(*msg, node, program);
  return &program;
}

const WalkProgram* WalkPlan::programWithoutNodes(const ROSMessage& msg) {
  const auto it = _without_nodes.find(&msg);
  if (it != _without_nodes.end()) {
    return it->second;
  }
  WalkProgram& program = _programs.emplace_back();
  _without_nodes[&msg] = &program;  // before its fields: a struct can contain itself, through a union
  addStruct(msg, nullptr, program);
  return &program;
}

void WalkPlan::addUnionCase(const UnionCaseField& union_case) {
  if (union_case.type.isBuiltin()) {
    return;
  }
  if (const ROSMessage* msg = findMessage(union_case.type, _library)) {
    _union_cases[&union_case] = programWithoutNodes(*msg);
  }
}

}  // namespace RosMsgParser
