#pragma once

#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "rosx_introspection/ros_field.hpp"
#include "rosx_introspection/ros_parser.hpp"
#include "rosx_introspection/serializer.hpp"

namespace RosMsgParser::test {

/// Writes down every event of a walk, in order.
class EventWriter : public MessageWriter {
 public:
  std::vector<std::string> events;

  void writeValue(const FieldLeaf& leaf, const Variant& value) override {
    std::ostringstream os;
    os.precision(17);
    os << leaf << " = " << value.getTypeID() << ":";
    if (value.getTypeID() == TIME) {
      const auto time = value.extract<Time>();
      os << time.sec << "," << time.nsec;
    } else if (value.getTypeID() == UINT64) {
      os << value.convert<uint64_t>();
    } else if (value.getTypeID() == INT64) {
      os << value.convert<int64_t>();
    } else {
      os << value.convert<double>();
    }
    events.push_back(os.str());
  }
  void writeString(const FieldLeaf& leaf, const std::string& value) override {
    events.push_back(leaf.toStdString() + " = '" + value + "'");
  }
  void writeEnum(const FieldLeaf& leaf, int32_t value, const std::string& name) override {
    events.push_back(leaf.toStdString() + " = " + name + "(" + std::to_string(value) + ")");
  }
  void writeBlob(const FieldLeaf& leaf, Span<const uint8_t> data) override {
    events.push_back(leaf.toStdString() + " = blob:" + std::string(data.begin(), data.end()));
  }
  void beginStruct(const ROSField& field) override {
    events.push_back("begin " + field.name());
  }
  void endStruct() override {
    events.push_back("end");
  }
  void finish() override {
    events.push_back("finish");
  }
};

/// Decodes like its base. The parser takes shortcuts only for deserializers it knows by their exact
/// class, so with this one every value is read one by one: the reference for the tests.
class OneByOneDeserializer : public NanoCDR_Deserializer {};

struct WalkResult {
  bool complete = false;
  bool refused = false;  // the walk threw
  size_t bytes_left = 0;
  std::vector<std::string> events;

  bool operator==(const WalkResult& other) const = default;
};

inline std::ostream& operator<<(std::ostream& os, const WalkResult& result) {
  os << "complete " << result.complete << ", refused " << result.refused << ", bytes left " << result.bytes_left;
  for (const auto& event : result.events) {
    os << "\n  " << event;
  }
  return os;
}

inline WalkResult Walk(
    const Parser& parser, Span<const uint8_t> buffer, Deserializer& deserializer, const WalkOptions& options = {}) {
  EventWriter writer;
  WalkResult result;
  try {
    result.complete = parser.walkSchema(buffer, &deserializer, &writer, options);
    result.bytes_left = deserializer.bytesLeft();
  } catch (const std::runtime_error&) {
    result.refused = true;
  }
  result.events = std::move(writer.events);
  return result;
}

inline std::vector<uint8_t> Bytes(const Serializer& serializer) {
  return {serializer.getBufferData(), serializer.getBufferData() + serializer.getBufferSize()};
}

}  // namespace RosMsgParser::test
