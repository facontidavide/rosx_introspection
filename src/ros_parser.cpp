/***** MIT License ****
 *
 *   Copyright (c) 2016-2024 Davide Faconti
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:
 *
 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.
 *
 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

#include "rosx_introspection/ros_parser.hpp"

#include <algorithm>
#include <functional>
#include <limits>
#include <type_traits>
#include <typeinfo>

#include "rosx_introspection/flat_message_writer.hpp"
#include "walk_plan.hpp"

#ifdef ROSX_HAS_JSON
#include "rapidjson/document.h"
#include "rapidjson/prettywriter.h"
#include "rapidjson/stringbuffer.h"
#include "rapidjson/writer.h"
#include "rosx_introspection/deserializer.hpp"
#endif

namespace RosMsgParser {
inline bool operator==(const std::string& a, const std::string_view& b) {
  return (a.size() == b.size() && std::strncmp(a.data(), b.data(), a.size()) == 0);
}

// Resolve the name of an enum value from a wire (CDR) value, matching against
// the DDS-compat (ordinal) value so that @value-annotated enums resolve
// correctly. Returns nullptr if there is no matching enumerator.
static const std::string* enumNameForDDSCompatValue(const EnumDefinition* enum_def,
                                                    int32_t enum_int) {
  if (!enum_def) {
    return nullptr;
  }
  for (const auto& ev : enum_def->values) {
    if (ev.ddsCompatValue() == enum_int) {
      return &ev.name;
    }
  }
  return nullptr;
}

// Push a @key bracket value (content only; the renderer adds the surrounding
// "[" "]"). A field can be reached through several @key levels (e.g. an outer
// "ArmID:3" and an inner "J1"); the values accumulate in order and are rolled
// back per scope by resizing key_suffixes.
static void pushKeySuffix(FieldLeaf& leaf, const std::string& value) {
  KeySuffix suffix;
  suffix.assign(value.data(), value.size());
  leaf.key_suffixes.push_back(suffix);
}

Parser::Parser(const std::string& topic_name, const ROSType& msg_type, const std::string& definition,
               SchemaFormat format)
    : _global_warnings(&std::cerr),
      _topic_name(topic_name),
      _discard_large_array(DISCARD_LARGE_ARRAYS),
      _max_array_size(100),
      _blob_policy(STORE_BLOB_AS_COPY),
      _dummy_root_field(new ROSField(msg_type, topic_name)) {
  if (format == DDS_IDL) {
    _schema = ParseIDL(topic_name, msg_type, definition);
  } else {
    auto parsed_msgs = ParseMessageDefinitions(definition, msg_type);
    _schema = BuildMessageSchema(topic_name, parsed_msgs);
  }
  _walk_plan = std::make_shared<const WalkPlan>(*_schema);
}

const std::shared_ptr<MessageSchema>& Parser::getSchema() const {
  return _schema;
}

ROSMessage::Ptr Parser::getMessageByType(const ROSType& type) const {
  for (const auto& [msg_type, msg] : _schema->msg_library) {
    if (msg_type == type) {
      return msg;
    }
  }
  return {};
}

//=============================================================================
// Unified schema walk: walkSchema()
//=============================================================================

namespace {

/// Calls func(U{}) with the unsigned type of the given size.
template <typename Func>
void withWidth(uint8_t width, Func&& func) {
  switch (width) {
    case 1:
      return func(uint8_t{});
    case 2:
      return func(uint16_t{});
    case 4:
      return func(uint32_t{});
    default:
      return func(uint64_t{});
  }
}

/// Reads through the virtual interface: any deserializer.
struct VirtualSource {
  Deserializer& deserializer;

  Variant value(BuiltinType type) {
    return deserializer.deserialize(type);
  }
  /// Call func(i, value) for each of the next `count` values.
  template <typename Func>
  void values(const WalkOp& op, uint32_t count, Func&& func) {
    const BuiltinType type = op.field->type().typeID();  // op.type does not tell BYTE from UINT8
    for (uint32_t i = 0; i < count; i++) {
      func(i, deserializer.deserialize(type));
    }
  }
  uint32_t length() {
    return deserializer.deserializeUInt32();
  }
  void string(std::string& out) {
    deserializer.deserializeString(out);
  }
  bool hasOptionalMember() {
    return deserializer.hasOptionalMember();
  }
  const uint8_t* position() const {
    return deserializer.getCurrentPtr();
  }
  size_t bytesLeft() const {
    return deserializer.bytesLeft();
  }
  void jump(size_t bytes) {
    deserializer.jump(bytes);
  }
};

/// The same, for a NanoCDR_Deserializer: works on its decoder, so that reading a value is inlined.
struct CdrSource {
  NanoCDR_Deserializer& deserializer;
  nanocdr::Decoder& decoder;

  Variant value(BuiltinType type) {
    return deserializer.deserialize(type);
  }
  template <typename Func>
  void values(const WalkOp& op, uint32_t count, Func&& func) {
    withWidth(op.width, [&](auto width) {
      using Bits = decltype(width);
      const auto normalize = [&](Bits bits) { return op.type == BOOL ? Bits(bits != 0) : bits; };
      Variant value;
      if (const uint8_t* data = decoder.take(sizeof(Bits), count)) {
        for (uint32_t i = 0; i < count; i++) {
          value.assignBits(op.type, normalize(decoder.load<Bits>(data + i * sizeof(Bits))));
          func(i, value);
        }
        return;
      }
      for (uint32_t i = 0; i < count; i++) {  // the message is cut: up to the last value that is there
        Bits bits;
        decoder.decode(bits);
        value.assignBits(op.type, normalize(bits));
        func(i, value);
      }
    });
  }
  uint32_t length() {
    uint32_t out;
    decoder.decode(out);
    return out;
  }
  void string(std::string& out) {
    decoder.decode(out);
  }
  bool hasOptionalMember() {
    return decoder.hasMember();
  }
  const uint8_t* position() const {
    return decoder.currentBuffer().data();
  }
  size_t bytesLeft() const {
    return decoder.currentBuffer().size();
  }
  void jump(size_t bytes) {
    decoder.jump(bytes);
  }
};

/// What is known about the padding of the encoding that is being read.
enum class Padding {
  UNKNOWN,    ///< elements are never stepped over
  NONE,       ///< ROS 1
  PLAIN_CDR,  ///< each value is aligned to its own size, from the end of the 4-byte header
};

}  // namespace

/// A single walk: runs the program of the schema.
template <typename Source>
class Parser::Walker {
 public:
  Walker(
      const Parser& parser, Source source, Span<const uint8_t> buffer, MessageWriter* writer,
      const WalkOptions& options, Padding padding, std::string& string_buffer)
      : _parser(parser),
        _source(source),
        _buffer(buffer),
        _writer(writer),
        _options(options),
        _padding(padding),
        _string(string_buffer),
        _max_array_size(static_cast<int32_t>(parser._max_array_size)) {}

  /// Return false if an array that the writer should have received was cut or discarded.
  bool run() {
    _leaf.node = _parser._schema->field_tree.croot();
    walk(_parser._walk_plan->root(), true);
    return _entire_message_parsed;
  }

 private:
  void walk(const WalkProgram* program, bool store) {
    if (!program) {
      throw std::runtime_error("walkSchema: the definition of a type is missing");
    }
    walk(program->data(), program->data() + program->size(), store);
  }

  /// If not `store`, the values are read only to move forward.
  void walk(const WalkOp* op, const WalkOp* const end, bool store) {
    for (; op != end; op++) {
      if (_max_array_size == 0 && op->kind <= WalkOp::STRUCT && op->kind != WalkOp::END) {
        op += walkWithoutValues(*op, store);
        continue;
      }
      switch (op->kind) {
        case WalkOp::VALUES:
          if (store) {
            _source.values(*op, op->count, [&](uint32_t i, const Variant& value) {
              _leaf.node = op->node + i;
              _writer->writeValue(_leaf, value);
            });
          } else {
            _source.values(*op, op->count, [](uint32_t, const Variant&) {});
          }
          break;
        case WalkOp::TIME_VALUE:
        case WalkOp::STRING_VALUE:
        case WalkOp::ENUM:
        case WalkOp::UNION:
          if (store) {
            _leaf.node = op->node;
          }
          readValue(*op, op->kind, store);
          break;
        case WalkOp::BEGIN:
          if (!_silent) {
            _writer->beginStruct(*op->field);
          }
          break;
        case WalkOp::END:
          if (!_silent) {
            _writer->endStruct();
          }
          break;
        case WalkOp::STRUCT:
          walkStruct(*op, op->body, store && op->has_nodes);
          break;
        case WalkOp::ARRAY:
          if (store) {
            _leaf.node = op->node;
          }
          walkArray(*op, store);
          break;
        case WalkOp::OPTIONAL:
          _padding = Padding::UNKNOWN;  // the member has an alignment origin of its own
          if (!_source.hasOptionalMember()) {
            op += op->count;
          }
          break;
        case WalkOp::KEY:
          readKey(*op->field);
          break;
        case WalkOp::FORGET_KEYS:
          _leaf.key_suffixes.resize(_leaf.key_suffixes.size() - op->count);
          break;
      }
    }
  }

  /// With max_array_size 0, single values are treated as arrays of 1 element: discarded, or a blob if it is a
  /// byte. Return the number of operations that were done, besides this one.
  uint32_t walkWithoutValues(const WalkOp& op, bool store) {
    if (op.kind == WalkOp::VALUES && op.width == 1) {
      for (uint32_t i = 0; i < op.count; i++) {
        _leaf.node = store ? op.node + i : _leaf.node;
        readBlob(1, store);
      }
      return 0;
    }
    _entire_message_parsed = false;
    if (op.kind == WalkOp::BEGIN) {
      if (!_silent) {
        _writer->beginStruct(*op.field);
      }
      walk(&op + 1, &op + op.count, false);
      if (!_silent) {
        _writer->endStruct();
      }
      return op.count;
    }
    if (op.kind == WalkOp::VALUES) {
      _source.values(op, op.count, [](uint32_t, const Variant&) {});
    } else {
      readValue(op, op.kind, false);
    }
    return 0;
  }

  /// @key fields are read first, and become part of the path of the others.
  void readKey(const ROSField& field) {
    if (field.type().typeID() == STRING) {
      _source.string(_string);
      pushKeySuffix(_leaf, _string);
    } else if (field.getEnum()) {
      const auto value = _source.value(INT32).template convert<int32_t>();
      const std::string* name = enumNameForDDSCompatValue(field.getEnum(), value);
      pushKeySuffix(_leaf, name ? *name : std::to_string(value));
    } else {
      const auto value = _source.value(field.type().typeID()).template convert<int64_t>();
      _string.assign(field.name()).append(1, ':').append(std::to_string(value));
      pushKeySuffix(_leaf, _string);
    }
  }

  void walkArray(const WalkOp& op, bool store) {
    if (op.array_size != -1) {
      readArray(op, op.array_size, store);
      return;
    }

    // CDR sequence length is unsigned; assigning it to int32_t directly can wrap
    // negative and slip past the _max_array_size guard below. Reject a length
    // that could not fit in the remaining buffer, or in 31 bits, instead.
    const uint32_t declared_size = _source.length();
    if (declared_size > _source.bytesLeft() || declared_size > INT32_MAX) {
      throw std::runtime_error("Buffer overrun in walkSchema (declared sequence length exceeds remaining bytes)");
    }
    const auto count = static_cast<int32_t>(declared_size);

    if (store && _options.on_sequence && _options.on_sequence(_leaf, declared_size) == SequenceAction::COUNT_ONLY) {
      // Nothing of the elements reaches the writer, and what was not wanted is not reported as missing.
      const bool saved_entire_message_parsed = _entire_message_parsed;
      _silent = true;
      readArray(op, count, false);
      _silent = false;
      _entire_message_parsed = saved_entire_message_parsed;
      return;
    }
    readArray(op, count, store);
  }

  void readArray(const WalkOp& op, int32_t count, bool store) {
    const size_t index_position = _leaf.index_array.size();
    if (op.push_index) {
      // One index per dimension
      _leaf.index_array.resize(index_position + std::max<size_t>(1, op.field->arrayDimensions().size()));
    }

    const bool is_byte = op.width == 1;
    const bool is_blob_sequence =
        is_byte && op.array_size == -1 && static_cast<size_t>(count) > _parser._byte_sequence_blob_min;
    if (is_blob_sequence || (is_byte && count > _max_array_size)) {
      readBlob(count, store);
    } else {
      int32_t stored = store ? count : 0;
      if (count > _max_array_size) {
        stored = (store && !_parser._discard_large_array) ? _max_array_size : 0;
        _entire_message_parsed = false;
      }
      if (stored > 0) {
        readElements(op, static_cast<uint32_t>(stored), index_position, true);
      }
      // The rest is read only to move forward. If nobody expects the beginStruct() / endStruct() of the
      // elements either, they can be stepped over.
      if (const auto rest = static_cast<uint32_t>(count - stored)) {
        const bool can_skip = op.packed_width != 0 && (op.element == WalkOp::VALUES || _silent);
        if (!can_skip || !skipElements(op, rest)) {
          readElements(op, rest, index_position, false);
        }
      }
    }

    if (op.push_index) {
      _leaf.index_array.resize(index_position);
    }
  }

  void readBlob(int32_t size, bool store) {
    if (static_cast<size_t>(size) > _source.bytesLeft()) {
      throw std::runtime_error("Buffer overrun in walkSchema (blob)");
    }
    if (store) {
      _writer->writeBlob(_leaf, Span<const uint8_t>(_source.position(), size));
    }
    _source.jump(size);
  }

  void readElements(const WalkOp& op, uint32_t count, size_t index_position, bool store) {
    if (op.element == WalkOp::VALUES) {
      if (store) {
        _source.values(op, count, [&](uint32_t i, const Variant& value) {
          setIndex(op, i, index_position);
          _writer->writeValue(_leaf, value);
        });
      } else {
        _source.values(op, count, [](uint32_t, const Variant&) {});
      }
      return;
    }
    for (uint32_t i = 0; i < count; i++) {
      if (store) {
        setIndex(op, i, index_position);
      }
      if (op.element == WalkOp::STRUCT) {
        walkStruct(op, op.body, store && op.has_nodes);
      } else {
        readValue(op, op.element, store);
      }
    }
  }

  /// A single value of any kind but VALUES, BEGIN and END.
  void readValue(const WalkOp& op, WalkOp::Kind kind, bool store) {
    switch (kind) {
      case WalkOp::STRING_VALUE:
        _source.string(_string);
        if (store) {
          _writer->writeString(_leaf, _string);
        }
        break;
      case WalkOp::TIME_VALUE: {
        const Variant value = _source.value(op.type);
        if (store) {
          _writer->writeValue(_leaf, value);
        }
      } break;
      case WalkOp::ENUM: {
        const auto value = _source.value(INT32).template convert<int32_t>();
        if (store) {
          const std::string* name = enumNameForDDSCompatValue(op.field->getEnum(), value);
          static const std::string empty_str;
          _writer->writeEnum(_leaf, value, name ? *name : empty_str);
        }
      } break;
      case WalkOp::UNION:
        readUnion(op, store);
        break;
      default:
        walkStruct(op, op.body, store && op.has_nodes);
        break;
    }
  }

  void setIndex(const WalkOp& op, uint32_t i, size_t index_position) {
    if (!op.push_index) {
      return;
    }
    const auto& dims = op.field->arrayDimensions();
    if (dims.size() > 1) {
      // Compute multi-dimensional indices from flat index
      for (int d = static_cast<int>(dims.size()) - 1; d >= 0; d--) {
        _leaf.index_array[index_position + d] = static_cast<uint16_t>(i % dims[d]);
        i /= dims[d];
      }
    } else {
      _leaf.index_array[index_position] = static_cast<uint16_t>(i);
    }
  }

  void walkStruct(const WalkOp& op, const WalkProgram* body, bool store) {
    if (!_silent) {
      _writer->beginStruct(*op.field);
    }
    walk(body, store);
    if (!_silent) {
      _writer->endStruct();
    }
  }

  void readUnion(const WalkOp& op, bool store) {
    const DiscriminatedUnion& definition = *op.field->getUnion();
    const BuiltinType discriminant_type = toBuiltinType(definition.discriminant_type);
    std::string discriminant;
    if (discriminant_type == OTHER) {
      const auto value = _source.value(INT32).template convert<int32_t>();
      const auto& enums = _parser._schema->enum_library;
      const auto enum_it = enums.find(ROSType(definition.discriminant_type));
      if (enum_it != enums.end()) {
        for (const auto& enumerator : enum_it->second.values) {
          if (enumerator.value == value) {
            discriminant = enumerator.name;
            break;
          }
        }
      }
      if (discriminant.empty()) {
        discriminant = std::to_string(value);
      }
    } else {
      discriminant = std::to_string(_source.value(discriminant_type).template convert<int64_t>());
    }

    const UnionCaseField* active_case = nullptr;
    const auto case_it = definition.cases.find(discriminant);
    if (case_it != definition.cases.end()) {
      active_case = &case_it->second;
    } else if (definition.default_case) {
      active_case = &*definition.default_case;
    } else {
      return;
    }

    if (active_case->type.typeID() == STRING) {
      _source.string(_string);
      if (store) {
        _writer->writeString(_leaf, _string);
      }
    } else if (active_case->type.isBuiltin()) {
      const Variant value = _source.value(active_case->type.typeID());
      if (store) {
        _writer->writeValue(_leaf, value);
      }
    } else if (const WalkProgram* body = _parser._walk_plan->unionCase(active_case)) {
      // The field tree intentionally models a DDS union as a single leaf node: it
      // does NOT contain child nodes for the members of the union's active-case
      // struct (see recursiveTreeCreator in idl_parser.cpp / ros_message.cpp,
      // which does not recurse into union cases). We must still walk the case
      // struct so its bytes are consumed and the CDR cursor stays aligned, but
      // there is no cached path to emit values against, so do not store them.
      walkStruct(op, body, false);
    }
  }

  /// Step over the next `count` elements of `field` at once. False, and nothing is consumed, if the padding
  /// before them is not known or if they do not fit in what is left of the buffer.
  bool skipElements(const WalkOp& op, uint32_t count) {
    if (_padding == Padding::UNKNOWN) {
      return false;
    }
    const auto offset = static_cast<size_t>(_source.position() - _buffer.data());
    if (offset > _buffer.size()) {
      return false;
    }
    const size_t left = _buffer.size() - offset;
    // The 4 bytes of the CDR header do not count for the alignment.
    const size_t padding = (_padding == Padding::PLAIN_CDR) ? (size_t{4} - offset) & (op.packed_width - 1) : 0;
    const uint64_t bytes = op.packed_size * count;  // at most 31 and 32 bits
    if (padding > left || bytes > left - padding) {
      return false;
    }
    _source.jump(padding + static_cast<size_t>(bytes));
    if (_options.skipped_elements) {
      *_options.skipped_elements += count;
    }
    return true;
  }

  const Parser& _parser;
  Source _source;
  const Span<const uint8_t> _buffer;
  MessageWriter* const _writer;
  const WalkOptions& _options;
  Padding _padding;
  std::string& _string;  // each string is read here, and handed to the writer by reference
  const int32_t _max_array_size;
  FieldLeaf _leaf;
  bool _silent = false;  // inside a COUNT_ONLY sequence: no event at all
  bool _entire_message_parsed = true;
};

bool Parser::walkSchema(Span<const uint8_t> buffer, Deserializer* deserializer, MessageWriter* writer) const {
  static const WalkOptions no_options;
  return walkSchema(buffer, deserializer, writer, no_options);
}

bool Parser::walkSchema(
    Span<const uint8_t> buffer, Deserializer* deserializer, MessageWriter* writer, const WalkOptions& options) const {
  deserializer->init(buffer);

  // The capacity of the string buffer carries over from one walk to the next on the same thread, so a
  // steady stream of messages allocates nothing for its strings. Each walk owns the buffer while it runs:
  // a walk started from inside writeString() finds an empty one and leaves the caller's string alone.
  thread_local std::string spare_buffer;
  std::string string_buffer = std::move(spare_buffer);

  const auto walk = [&](auto source, Padding padding) {
    return Walker<decltype(source)>(*this, source, buffer, writer, options, padding, string_buffer).run();
  };

  // Shortcuts only for these exact classes: a derived one may read the bytes in another way, or need to see
  // every value.
  bool entire_message_parsed = false;
  const auto& deserializer_type = typeid(*deserializer);
  if (deserializer_type == typeid(NanoCDR_Deserializer)) {
    // Big or little endian. init() refused a buffer without header.
    const bool is_plain = buffer[0] == 0 && buffer[1] <= 1;
    auto& cdr = static_cast<NanoCDR_Deserializer&>(*deserializer);
    CdrSource source{cdr, *cdr._cdr_decoder};
    entire_message_parsed = walk(source, is_plain ? Padding::PLAIN_CDR : Padding::UNKNOWN);
  } else {
    const bool is_ros1 = deserializer_type == typeid(ROS_Deserializer);
    entire_message_parsed = walk(VirtualSource{*deserializer}, is_ros1 ? Padding::NONE : Padding::UNKNOWN);
  }
  writer->finish();

  spare_buffer = std::move(string_buffer);
  return entire_message_parsed;
}

// Opt D: Estimate field count for pre-reservation
static size_t estimateFieldCount(const ROSMessage* msg, const RosMessageLibrary& lib, int depth = 0) {
  if (depth > 10) {
    return 0;  // prevent infinite recursion
  }
  size_t count = 0;
  for (const auto& field : msg->fields()) {
    if (field.isConstant()) {
      continue;
    }
    if (field.type().isBuiltin() || field.getEnum() || field.getUnion()) {
      count++;
    } else {
      auto it = lib.find(field.type());
      if (it != lib.end()) {
        count += estimateFieldCount(it->second.get(), lib, depth + 1);
      }
    }
  }
  return count;
}

bool Parser::deserialize(Span<const uint8_t> buffer, FlatMessage* flat_container, Deserializer* deserializer) const {
  flat_container->schema = _schema;

  // Opt D: pre-reserve based on schema field count (cached after first call)
  if (_estimated_field_count == 0) {
    auto root_msg = _schema->field_tree.croot()->value()->getMessagePtr(_schema->msg_library);
    if (root_msg) {
      _estimated_field_count = estimateFieldCount(root_msg.get(), _schema->msg_library);
    }
  }
  if (flat_container->value.capacity() < _estimated_field_count) {
    flat_container->value.reserve(_estimated_field_count);
  }

  FlatMessageWriter writer(flat_container, _blob_policy);
  return walkSchema(buffer, deserializer, &writer);
}

//=============================================================================
// JSON support
//=============================================================================

#ifndef ROSX_HAS_JSON
bool Parser::deserializeIntoJson(
    Span<const uint8_t> buffer, std::string* json_txt, Deserializer* deserializer, int indent,
    bool ignore_constants) const {
  throw std::runtime_error("This version of rosx_introspection was built without JSON support");
  return false;
}
bool Parser::serializeFromJson(const std::string_view json_string, Serializer* serializer) const {
  throw std::runtime_error("This version of rosx_introspection was built without JSON support");
  return false;
}

#else

// For now, deserializeIntoJson uses the legacy implementation with IDL support added.
// A full JsonMessageWriter that builds hierarchical JSON from the walkSchema events
// is planned as a follow-up.
bool Parser::deserializeIntoJson(
    Span<const uint8_t> buffer, std::string* json_txt, Deserializer* deserializer, int indent,
    bool ignore_constants) const {
  deserializer->init(buffer);

  rapidjson::Document json_document;
  rapidjson::Document::AllocatorType& alloc = json_document.GetAllocator();

  std::function<void(const ROSMessage*, rapidjson::Value&)> deserializeImpl;

  deserializeImpl = [&](const ROSMessage* msg_node, rapidjson::Value& json_value) {
    for (const ROSField& field : msg_node->fields()) {
      if (field.isConstant() && ignore_constants) {
        continue;
      }
      // Note: @key fields are included in JSON output as regular fields.
      // In FlatMessage they become path suffixes, but JSON has no path concept.

      const ROSType& field_type = field.type();
      auto field_name = rapidjson::StringRef(field.name().data(), field.name().size());

      // Handle @optional fields
      if (field.isOptional()) {
        bool is_present = deserializer->hasOptionalMember();
        if (!is_present) {
          continue;
        }
      }

      int32_t array_size = field.arraySize();
      if (array_size == -1) {
        // See the matching guard in walkImpl: a CDR sequence length is unsigned
        // and must not be trusted past what the buffer actually has left.
        const uint32_t declared_size = deserializer->deserializeUInt32();
        if (declared_size > deserializer->bytesLeft() || declared_size > INT32_MAX) {
          throw std::runtime_error("Buffer overrun in deserializeIntoJson (declared sequence length exceeds remaining bytes)");
        }
        array_size = static_cast<int32_t>(declared_size);
      }

      const bool skip_large_byte_array =
          field.isArray() && array_size > static_cast<int32_t>(_max_array_size) && field_type.isBuiltin() &&
          builtinSize(field_type.typeID()) == 1;

      if (skip_large_byte_array) {
        if (static_cast<size_t>(array_size) > deserializer->bytesLeft()) {
          throw std::runtime_error("Buffer overrun in blob");
        }
        deserializer->jump(array_size);
      } else {
        rapidjson::Value array_value(rapidjson::kArrayType);

        for (int i = 0; i < array_size; i++) {
          rapidjson::Value new_value;
          new_value.SetObject();

          // Handle enum fields
          if (field.getEnum() != nullptr) {
            new_value.SetInt(deserializer->deserialize(INT32).convert<int32_t>());
          }
          // Handle union fields
          else if (field.getUnion() != nullptr) {
            const auto* union_def = field.getUnion();
            auto disc_type = toBuiltinType(union_def->discriminant_type);
            std::string disc_value_str;

            if (disc_type == OTHER) {
              Variant disc_var = deserializer->deserialize(INT32);
              int32_t disc_int = disc_var.convert<int32_t>();
              auto enum_it = _schema->enum_library.find(ROSType(union_def->discriminant_type));
              if (enum_it != _schema->enum_library.end()) {
                for (const auto& ev : enum_it->second.values) {
                  if (ev.value == disc_int) {
                    disc_value_str = ev.name;
                    break;
                  }
                }
              }
              if (disc_value_str.empty()) {
                disc_value_str = std::to_string(disc_int);
              }
            } else {
              Variant disc_var = deserializer->deserialize(disc_type);
              disc_value_str = std::to_string(disc_var.convert<int64_t>());
            }

            auto case_it = union_def->cases.find(disc_value_str);
            const UnionCaseField* active_case = nullptr;
            if (case_it != union_def->cases.end()) {
              active_case = &case_it->second;
            } else if (union_def->default_case) {
              active_case = &union_def->default_case.value();
            }

            if (active_case) {
              if (active_case->type.typeID() == STRING) {
                std::string s;
                deserializer->deserializeString(s);
                new_value.SetString(s.c_str(), s.length(), alloc);
              } else if (active_case->type.isBuiltin()) {
                auto v = deserializer->deserialize(active_case->type.typeID());
                switch (active_case->type.typeID()) {
                  case FLOAT32:
                    new_value.SetFloat(v.convert<float>());
                    break;
                  case FLOAT64:
                    new_value.SetDouble(v.convert<double>());
                    break;
                  case UINT64:
                    new_value.SetUint64(v.convert<uint64_t>());
                    break;
                  case INT64:
                    new_value.SetInt64(v.convert<int64_t>());
                    break;
                  default:
                    new_value.SetInt(v.convert<int32_t>());
                    break;
                }
              } else {
                auto case_msg_it = _schema->msg_library.find(active_case->type);
                if (case_msg_it != _schema->msg_library.end()) {
                  deserializeImpl(case_msg_it->second.get(), new_value);
                }
              }
            }
          } else {
            // Standard field handling
            switch (field_type.typeID()) {
              case BOOL:
                new_value.SetBool(deserializer->deserialize(field_type.typeID()).convert<uint8_t>());
                break;
              case CHAR: {
                char c = deserializer->deserialize(field_type.typeID()).convert<int8_t>();
                new_value.SetString(&c, 1, alloc);
              } break;
              case BYTE:
              case UINT8:
              case UINT16:
              case UINT32:
                new_value.SetUint(deserializer->deserialize(field_type.typeID()).convert<uint32_t>());
                break;
              case UINT64:
                new_value.SetUint64(deserializer->deserialize(field_type.typeID()).convert<uint64_t>());
                break;
              case INT8:
              case INT16:
              case INT32:
                new_value.SetInt(deserializer->deserialize(field_type.typeID()).convert<int32_t>());
                break;
              case INT64:
                new_value.SetInt64(deserializer->deserialize(field_type.typeID()).convert<int64_t>());
                break;
              case FLOAT32:
                new_value.SetFloat(deserializer->deserialize(field_type.typeID()).convert<float>());
                break;
              case FLOAT64:
                new_value.SetDouble(deserializer->deserialize(field_type.typeID()).convert<double>());
                break;
              case TIME:
              case DURATION: {
                int sec = deserializer->deserialize(INT32).convert<int32_t>();
                int nsec = deserializer->deserialize(INT32).convert<int32_t>();
                rapidjson::Value sec_val;
                sec_val.SetInt(sec);
                new_value.AddMember("secs", sec_val, alloc);
                rapidjson::Value nsec_val;
                nsec_val.SetInt(nsec);
                new_value.AddMember("nsecs", nsec_val, alloc);
              } break;
              case STRING: {
                std::string s;
                deserializer->deserializeString(s);
                new_value.SetString(s.c_str(), s.length(), alloc);
              } break;
              case OTHER: {
                auto msg_node_child = field.getMessagePtr(_schema->msg_library);
                deserializeImpl(msg_node_child.get(), new_value);
              } break;
            }
          }

          if (field.isArray()) {
            array_value.PushBack(new_value, alloc);
          } else {
            json_value.AddMember(field_name, new_value, alloc);
          }
        }

        if (field.isArray()) {
          json_value.AddMember(field_name, array_value, alloc);
        }
      }
    }
  };

  rapidjson::Value& json_node = json_document.SetObject();
  auto root_msg = _schema->field_tree.croot()->value()->getMessagePtr(_schema->msg_library);
  deserializeImpl(root_msg.get(), json_node);

  thread_local rapidjson::StringBuffer json_buffer;
  json_buffer.Reserve(65536);
  json_buffer.Clear();

  if (indent == 0) {
    rapidjson::Writer<
        rapidjson::StringBuffer, rapidjson::UTF8<>, rapidjson::UTF8<>, rapidjson::CrtAllocator,
        rapidjson::kWriteDefaultFlags | rapidjson::kWriteNanAndInfFlag>
        json_writer(json_buffer);
    json_document.Accept(json_writer);
    *json_txt = json_buffer.GetString();
  } else {
    rapidjson::PrettyWriter<rapidjson::StringBuffer> json_writer(json_buffer);
    json_writer.SetIndent(' ', indent);
    json_document.Accept(json_writer);
    *json_txt = json_buffer.GetString();
  }

  return true;
}

//-----------------------------------------------------------------------------
// serializeFromJson
//-----------------------------------------------------------------------------

namespace {
template <typename T>
T readJsonValue(rapidjson::Value* value_field, std::string_view field_name) {
  if (!value_field) {
    return T{};
  }
  if constexpr (std::is_unsigned_v<T> && std::is_integral_v<T>) {
    if (!value_field->IsUint64()) {
      throw std::runtime_error("Expected unsigned integer in field: " + std::string(field_name));
    }
    auto v = value_field->GetUint64();
    if (v > std::numeric_limits<T>::max()) {
      throw std::runtime_error("Value out of range in field: " + std::string(field_name));
    }
    return static_cast<T>(v);
  } else if constexpr (std::is_signed_v<T> && std::is_integral_v<T>) {
    if (!value_field->IsInt64()) {
      throw std::runtime_error("Expected integer in field: " + std::string(field_name));
    }
    auto v = value_field->GetInt64();
    if (v < std::numeric_limits<T>::min() || v > std::numeric_limits<T>::max()) {
      throw std::runtime_error("Value out of range in field: " + std::string(field_name));
    }
    return static_cast<T>(v);
  } else {
    static_assert(std::is_floating_point_v<T>);
    if (!value_field->IsNumber()) {
      throw std::runtime_error("Expected number in field: " + std::string(field_name));
    }
    return static_cast<T>(value_field->GetDouble());
  }
}
}  // namespace

bool Parser::serializeFromJson(const std::string_view json_string, Serializer* serializer) const {
  rapidjson::Document json_document;
  json_document.Parse(json_string.data(), json_string.size());
  if (json_document.HasParseError()) {
    throw std::runtime_error("Failed to parse JSON input");
  }
  if (!json_document.IsObject()) {
    throw std::runtime_error("JSON root must be an object");
  }
  serializer->reset();

  std::function<void(const ROSMessage*, rapidjson::Value*)> serializeImpl;

  serializeImpl = [&](const ROSMessage* msg_node, rapidjson::Value* json_value) {
    if (json_value && !json_value->IsObject()) {
      throw std::runtime_error("Expected JSON object while serializing nested message");
    }

    for (const ROSField& field : msg_node->fields()) {
      if (field.isConstant()) {
        continue;
      }
      const ROSType& field_type = field.type();
      const auto field_name = rapidjson::StringRef(field.name().data(), field.name().size());

      // Handle enum fields: serialize as INT32
      if (field.getEnum() != nullptr) {
        rapidjson::Value* field_json_value = nullptr;
        if (json_value && json_value->HasMember(field_name.s)) {
          field_json_value = &((*json_value)[field_name.s]);
        }
        int32_t val = field_json_value ? readJsonValue<int32_t>(field_json_value, field.name()) : 0;
        serializer->serialize(INT32, Variant(val));
        continue;
      }

      // Handle union fields: not supported in JSON serialization
      if (field.getUnion() != nullptr) {
        throw std::runtime_error("serializeFromJson not supported for union fields: " + field.name());
      }

      rapidjson::Value* field_json_value = nullptr;
      if (json_value && json_value->HasMember(field_name.s)) {
        field_json_value = &((*json_value)[field_name.s]);
      }

      const bool has_json_value = (field_json_value != nullptr);
      const bool is_array = field.isArray();
      const bool is_dynamic_array = is_array && field.arraySize() == -1;
      const bool is_fixed_array = is_array && field.arraySize() != -1;

      if (has_json_value && (is_array != field_json_value->IsArray())) {
        throw std::runtime_error(std::string("IsArray() mismatch in field: ") + field.name());
      }

      uint32_t array_size = field.arraySize();
      if (is_dynamic_array) {
        array_size = has_json_value ? static_cast<uint32_t>(field_json_value->GetArray().Size()) : 0;
        serializer->serializeUInt32(array_size);
      }
      if (has_json_value && is_fixed_array) {
        auto actual_size = static_cast<uint32_t>(field_json_value->GetArray().Size());
        if (array_size != actual_size) {
          throw std::runtime_error(std::string("Fixed array size mismatch in field: ") + field.name());
        }
      }

      const auto type_id = field_type.typeID();
      const auto fname = field.name();

      for (uint32_t i = 0; i < array_size; i++) {
        rapidjson::Value* value_field = nullptr;
        if (has_json_value) {
          value_field = is_array ? &(field_json_value->GetArray()[i]) : field_json_value;
        }

        switch (type_id) {
          case BOOL: {
            bool value = value_field ? value_field->GetBool() : false;
            serializer->serialize(type_id, value);
          } break;
          case CHAR: {
            char c = '\0';
            if (value_field && value_field->IsString() && value_field->GetStringLength() > 0) {
              c = value_field->GetString()[0];
            }
            serializer->serialize(type_id, c);
          } break;
          case BYTE:
          case UINT8:
            serializer->serialize(type_id, readJsonValue<uint8_t>(value_field, fname));
            break;
          case UINT16:
            serializer->serialize(type_id, readJsonValue<uint16_t>(value_field, fname));
            break;
          case UINT32:
            serializer->serialize(type_id, readJsonValue<uint32_t>(value_field, fname));
            break;
          case UINT64:
            serializer->serialize(type_id, readJsonValue<uint64_t>(value_field, fname));
            break;
          case INT8:
            serializer->serialize(type_id, readJsonValue<int8_t>(value_field, fname));
            break;
          case INT16:
            serializer->serialize(type_id, readJsonValue<int16_t>(value_field, fname));
            break;
          case INT32:
            serializer->serialize(type_id, readJsonValue<int32_t>(value_field, fname));
            break;
          case INT64:
            serializer->serialize(type_id, readJsonValue<int64_t>(value_field, fname));
            break;
          case FLOAT32:
            serializer->serialize(type_id, readJsonValue<float>(value_field, fname));
            break;
          case FLOAT64:
            serializer->serialize(type_id, readJsonValue<double>(value_field, fname));
            break;
          case DURATION:
          case TIME: {
            int32_t secs = 0;
            int32_t nsecs = 0;
            if (value_field) {
              if (!value_field->IsObject()) {
                throw std::runtime_error(std::string("Expected time/duration object in field: ") + fname);
              }
              auto sec_it = value_field->FindMember("secs");
              auto nsec_it = value_field->FindMember("nsecs");
              if (sec_it == value_field->MemberEnd() || nsec_it == value_field->MemberEnd()) {
                throw std::runtime_error(std::string("Missing secs/nsecs in field: ") + fname);
              }
              secs = readJsonValue<int32_t>(&sec_it->value, fname);
              nsecs = readJsonValue<int32_t>(&nsec_it->value, fname);
            }
            serializer->serializeUInt32(static_cast<uint32_t>(secs));
            serializer->serializeUInt32(static_cast<uint32_t>(nsecs));
          } break;
          case STRING: {
            if (value_field) {
              const char* str = value_field->GetString();
              uint32_t len = value_field->GetStringLength();
              serializer->serializeString(std::string(str, len));
            } else {
              serializer->serializeString("");
            }
          } break;
          case OTHER: {
            auto msg_node_child = field.getMessagePtr(_schema->msg_library);
            if (!msg_node_child) {
              throw std::runtime_error(std::string("Missing ROSType in library for field: ") + fname);
            }
            serializeImpl(msg_node_child.get(), value_field);
          } break;
        }
      }
    }
  };

  auto root_msg = _schema->field_tree.croot()->value()->getMessagePtr(_schema->msg_library);
  rapidjson::Value& json_root = json_document;
  serializeImpl(root_msg.get(), &json_root);

  return true;
}

#endif

//=============================================================================
// applyVisitorToBuffer (unchanged from original)
//=============================================================================

void Parser::applyVisitorToBuffer(const ROSType& /*msg_type*/, Span<uint8_t>& /*buffer*/,
                                  VisitingCallback /*callback*/) const {
  throw std::runtime_error("applyVisitorToBuffer is not implemented");
}

}  // namespace RosMsgParser
