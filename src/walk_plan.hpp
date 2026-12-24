#pragma once

#include <deque>
#include <unordered_map>
#include <vector>

#include "rosx_introspection/ros_message.hpp"

namespace RosMsgParser {

struct WalkOp;

/// The operations that read a struct, in the order of its bytes. Structs that are neither in an array nor
/// optional members of a union are expanded in place, so most messages are a single list.
using WalkProgram = std::vector<WalkOp>;

/// A step of the walk. What is here follows from the schema: it is worked out once per parser, and not for
/// every message.
struct WalkOp {
  enum Kind : uint8_t {
    VALUES,        ///< `count` consecutive fields, each a builtin value of the same type
    TIME_VALUE,    ///< time or duration
    STRING_VALUE,  //
    ENUM,
    UNION,
    BEGIN,       ///< of a struct that is expanded in the next `count` operations; the last is its END
    END,         //
    STRUCT,      ///< a struct that is not expanded: see `body`
    ARRAY,       ///< array or sequence; the kind of the elements is `element`
    OPTIONAL,    ///< the next `count` operations are done only if the member is present
    KEY,         ///< @key field: becomes part of the path of the others
    FORGET_KEYS  ///< the last `count` keys
  };

  Kind kind = VALUES;
  Kind element = VALUES;      ///< of an ARRAY: VALUES, TIME_VALUE, STRING_VALUE, ENUM, UNION or STRUCT
  BuiltinType type = OTHER;   ///< of the values, as a deserializer returns it
  uint8_t width = 0;          ///< bytes of each of the VALUES
  bool push_index = false;    ///< ARRAY whose elements are identified by their position, not by a @key
  bool has_nodes = true;      ///< false: `body` has no nodes, its values can't reach the writer
  uint32_t count = 1;         ///< see Kind
  int32_t array_size = 1;     ///< of an ARRAY; -1: sequence
  uint32_t packed_width = 0;  ///< width of all the values of an element, or 0 if they are not all equal.
                              ///< Such elements follow each other without padding...
  uint64_t packed_size = 0;   ///< ...and this is the size of each
  const ROSField* field = nullptr;
  const FieldTreeNode* node = nullptr;  ///< of the first of the VALUES; the others follow it
  const WalkProgram* body = nullptr;    ///< of a STRUCT, or of the elements. nullptr: its type is unknown
};

/// The program of a schema. It holds pointers into the schema, which must outlive it and not change.
class WalkPlan {
 public:
  explicit WalkPlan(const MessageSchema& schema);

  WalkPlan(const WalkPlan&) = delete;
  WalkPlan& operator=(const WalkPlan&) = delete;

  /// nullptr if the type of the root is not in the library.
  const WalkProgram* root() const {
    return _root;
  }

  /// Program of the struct that is a case of a union, or nullptr if its type is not in the library.
  /// Its operations have no nodes: its values can't reach the writer.
  const WalkProgram* unionCase(const UnionCaseField* union_case) const {
    const auto it = _union_cases.find(union_case);
    return it == _union_cases.end() ? nullptr : it->second;
  }

 private:
  /// An element whose values all have the same width, whatever their number and nesting. Such values follow
  /// each other without padding, so `count` elements take `count * size` bytes after the first alignment.
  struct PackedElement {
    uint32_t width = 0;  ///< of each value. 0: the element is not packed
    uint64_t size = 0;   ///< of the element
  };

  void addStruct(const ROSMessage& msg, const FieldTreeNode* node, WalkProgram& out);
  void addField(const ROSField& field, const FieldTreeNode* node, WalkProgram& out);
  void addUnionCase(const UnionCaseField& union_case);
  const WalkProgram* programWithoutNodes(const ROSMessage& msg);
  PackedElement packedElement(const ROSField& field);
  const WalkProgram* bodyOf(const ROSField& field, const FieldTreeNode* node, bool& has_nodes);

  const RosMessageLibrary& _library;
  std::deque<WalkProgram> _programs;  // a deque, because its elements do not move
  std::unordered_map<const ROSMessage*, const WalkProgram*> _without_nodes;
  std::unordered_map<const UnionCaseField*, const WalkProgram*> _union_cases;
  std::unordered_map<const ROSMessage*, PackedElement> _packed;
  const WalkProgram* _root = nullptr;
};

}  // namespace RosMsgParser
