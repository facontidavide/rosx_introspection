#include "rosx_introspection/flat_message_writer.hpp"

#include <algorithm>

#include "rosx_introspection/ros_parser.hpp"

namespace RosMsgParser {

namespace {
template <typename Container>
inline void ExpandVectorIfNecessary(Container& container, size_t new_size) {
  if (container.size() <= new_size) {
    const size_t increased_size = std::max(size_t(32), container.size() * 2);
    container.resize(increased_size);
  }
}
/// `dst` is the entry of the previous message at the same position: nearly always of the same shape.
template <typename Vector>
inline void copyVector(Vector& dst, const Vector& src) {
  if (dst.size() == src.size()) {
    std::copy(src.begin(), src.end(), dst.begin());
  } else {
    dst = src;
  }
}

inline void copyLeaf(FieldLeaf& dst, const FieldLeaf& src) {
  dst.node = src.node;
  copyVector(dst.index_array, src.index_array);
  copyVector(dst.key_suffixes, src.key_suffixes);
}
}  // namespace

FlatMessageWriter::FlatMessageWriter(FlatMessage* flat, int blob_policy)
    : _flat(flat), _copy_blobs(blob_policy == Parser::STORE_BLOB_AS_COPY) {}

void FlatMessageWriter::writeValue(const FieldLeaf& leaf, const Variant& value) {
  ExpandVectorIfNecessary(_flat->value, _value_index);
  auto& entry = _flat->value[_value_index++];
  copyLeaf(entry.first, leaf);
  entry.second = value;
}

void FlatMessageWriter::writeString(const FieldLeaf& leaf, const std::string& str) {
  ExpandVectorIfNecessary(_flat->value, _value_index);
  auto& entry = _flat->value[_value_index++];
  copyLeaf(entry.first, leaf);
  entry.second.assign(str.data(), str.size());
}

void FlatMessageWriter::writeEnum(const FieldLeaf& leaf, int32_t value, const std::string& /*name*/) {
  writeValue(leaf, Variant(value));
}

void FlatMessageWriter::writeBlob(const FieldLeaf& leaf, Span<const uint8_t> data) {
  ExpandVectorIfNecessary(_flat->blob, _blob_index);
  auto& entry = _flat->blob[_blob_index++];
  copyLeaf(entry.first, leaf);

  if (_copy_blobs) {
    ExpandVectorIfNecessary(_flat->blob_storage, _blob_storage_index);
    auto& storage = _flat->blob_storage[_blob_storage_index++];
    storage.assign(data.data(), data.data() + data.size());
    entry.second = Span<const uint8_t>(storage.data(), storage.size());
  } else {
    entry.second = data;
  }
}

void FlatMessageWriter::finish() {
  _flat->value.resize(_value_index);
  _flat->blob.resize(_blob_index);
  _flat->blob_storage.resize(_blob_storage_index);
}

}  // namespace RosMsgParser
