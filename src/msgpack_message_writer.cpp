#include "rosx_introspection/msgpack_message_writer.hpp"

#include <algorithm>
#include <cstring>

#include "rosx_introspection/contrib/msgpack.hpp"

namespace RosMsgParser {

MsgpackMessageWriter::MsgpackMessageWriter(std::vector<uint8_t>* output) : _output(output) {
  // The size of the previous message is kept, so that its bytes are not set to zero before being overwritten.
  _output->reserve(64 * 1024);
  _offset = 5;  // placeholder of the map header
  _count = 0;
  ensureCapacity(0);
  // If the walk throws, the header of the previous message must not make this one look valid
  std::fill_n(_output->begin(), _offset, uint8_t(0));
}

void MsgpackMessageWriter::ensureCapacity(size_t additional) {
  const size_t required = _offset + additional;
  if (required <= _output->size()) {
    return;
  }
  if (required > _output->capacity()) {
    _output->reserve(std::max(required, 2 * _output->capacity()));
  }
  // In steps: finish() cuts what is not used
  _output->resize(std::min(_output->capacity(), required + 1024));
}

static uint32_t stringHeaderSize(size_t len) {
  return len <= static_cast<size_t>(msgpack::Format::FIXSTR_MAX_LEN) ? 1 : len <= 0xff ? 2 : len <= 0xffff ? 3 : 5;
}

void MsgpackMessageWriter::writeKey(const FieldLeaf& leaf, size_t value_size) {
  const size_t max_size = leaf.maxPathSize();
  ensureCapacity(5 + max_size + value_size);
  uint8_t* const data = _output->data() + _offset;
  // The path is written in its place, after a header whose size depends on the size of the path
  const uint32_t expected_header = stringHeaderSize(max_size);
  const size_t size = leaf.writePath(reinterpret_cast<char*>(data + expected_header));
  const uint32_t header = stringHeaderSize(size);
  if (header != expected_header) {
    std::memmove(data + header, data + expected_header, size);
  }
  msgpack::pack_string_header(data, size);
  _offset += header + size;
}

void MsgpackMessageWriter::writeValue(const FieldLeaf& leaf, const Variant& value) {
  writeKey(leaf, 9);
  switch (value.getTypeID()) {
    case UINT64:
      _offset += msgpack::pack_uint(_output->data() + _offset, value.extract<uint64_t>());
      break;
    case FLOAT64:
      _offset += msgpack::pack_double(_output->data() + _offset, value.extract<double>());
      break;
    case FLOAT32:
      _offset += msgpack::pack_float(_output->data() + _offset, value.extract<float>());
      break;
    case BOOL:
      _offset += msgpack::pack_bool(_output->data() + _offset, value.extract<bool>());
      break;
    default:
      _offset += msgpack::pack_int(_output->data() + _offset, value.convert<int64_t>());
      break;
  }
  _count++;
}

void MsgpackMessageWriter::writeString(const FieldLeaf& leaf, const std::string& value) {
  writeKey(leaf, 5 + value.size());
  _offset += msgpack::pack_string(_output->data() + _offset, value);
  _count++;
}

void MsgpackMessageWriter::writeEnum(const FieldLeaf& leaf, int32_t int_value,
                                    const std::string& /*enum_name*/) {
  writeKey(leaf, 9);
  _offset += msgpack::pack_int(_output->data() + _offset, int_value);
  _count++;
}

void MsgpackMessageWriter::finish() {
  uint8_t header[5];
  uint32_t header_size = msgpack::pack_map(header, _count);

  if (header_size < 5) {
    size_t gap = 5 - header_size;
    std::memmove(_output->data() + header_size, _output->data() + 5, _offset - 5);
    _offset -= gap;
  }
  std::memcpy(_output->data(), header, header_size);
  _output->resize(_offset);
}

}  // namespace RosMsgParser
