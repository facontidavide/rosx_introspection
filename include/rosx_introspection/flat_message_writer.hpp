#pragma once

#include <cstddef>

#include "rosx_introspection/message_writer.hpp"

namespace RosMsgParser {

struct FlatMessage;
class Parser;

class FlatMessageWriter : public MessageWriter {
 public:
  FlatMessageWriter(FlatMessage* flat, int blob_policy);

  FlatMessageWriter(const FlatMessageWriter&) = delete;
  FlatMessageWriter& operator=(const FlatMessageWriter&) = delete;

  void writeValue(const FieldLeaf& leaf, const Variant& value) override;
  void writeString(const FieldLeaf& leaf, const std::string& str) override;
  void writeEnum(const FieldLeaf& leaf, int32_t value, const std::string& name) override;
  void writeBlob(const FieldLeaf& leaf, Span<const uint8_t> data) override;
  void finish() override;

 private:
  FlatMessage* _flat;
  bool _copy_blobs;
  size_t _value_index = 0;
  size_t _blob_index = 0;
  size_t _blob_storage_index = 0;
};

}  // namespace RosMsgParser
