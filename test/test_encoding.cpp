#include <gtest/gtest.h>

#include <functional>

#include "json_support.hpp"
#include "rosx_introspection/deserializer.hpp"
#include "rosx_introspection/msgpack_message_writer.hpp"
#include "rosx_introspection/msgpack_utils.hpp"
#include "rosx_introspection/ros_message.hpp"
#include "rosx_introspection/ros_parser.hpp"
#include "rosx_introspection/serializer.hpp"

using namespace RosMsgParser;

TEST(NanoDeserializer, RejectsTruncatedCdrHeader) {
  NanoCDR_Deserializer deserializer;
  const uint8_t header[] = {0, 1, 0, 0};
  for (size_t size = 0; size < sizeof(header); ++size) {
    EXPECT_THROW(deserializer.init(Span<const uint8_t>(header, size)), std::runtime_error);
  }
  EXPECT_THROW(deserializer.init(Span<const uint8_t>{}), std::runtime_error);
  // A complete header is a valid CDR payload for an empty ROS message.
  EXPECT_NO_THROW(deserializer.init(Span<const uint8_t>(header, sizeof(header))));
  EXPECT_EQ(deserializer.bytesLeft(), 0u);
}

TEST(NanoSerializer, RoundTrip) {
  // Create and initialize serializer
  NanoCDR_Serializer serializer;
  serializer.reset();

  // Serialize test data
  serializer.serialize(BOOL, Variant(uint8_t(1)));  // bool is stored as uint8_t in ROS
  serializer.serialize(INT8, Variant(int8_t(-42)));
  serializer.serialize(UINT8, Variant(uint8_t(200)));
  serializer.serialize(INT16, Variant(int16_t(-1000)));
  serializer.serialize(UINT16, Variant(uint16_t(50000)));
  serializer.serialize(INT32, Variant(int32_t(-100000)));
  serializer.serialize(UINT32, Variant(uint32_t(3000000000)));
  serializer.serialize(INT64, Variant(int64_t(-9223372036854775807LL)));
  serializer.serialize(UINT64, Variant(uint64_t(18446744073709551615ULL)));
  serializer.serialize(FLOAT32, Variant(float(3.14159f)));
  serializer.serialize(FLOAT64, Variant(double(2.718281828)));
  serializer.serializeString("Hello, ROS!");

  // Time (seconds and nanoseconds)
  serializer.serialize(UINT32, Variant(uint32_t(1234567890)));  // seconds
  serializer.serialize(UINT32, Variant(uint32_t(123456789)));   // nanoseconds

  // Duration (seconds and nanoseconds)
  serializer.serialize(INT32, Variant(int32_t(3600)));       // seconds
  serializer.serialize(INT32, Variant(int32_t(500000000)));  // nanoseconds

  // int32 array with 3 elements
  serializer.serializeUInt32(3);  // array size
  serializer.serialize(INT32, Variant(int32_t(10)));
  serializer.serialize(INT32, Variant(int32_t(20)));
  serializer.serialize(INT32, Variant(int32_t(30)));

  // float64[3] fixed array
  serializer.serialize(FLOAT64, Variant(double(1.1)));
  serializer.serialize(FLOAT64, Variant(double(2.2)));
  serializer.serialize(FLOAT64, Variant(double(3.3)));

  // string array with 2 elements
  serializer.serializeUInt32(2);  // array size
  serializer.serializeString("first");
  serializer.serializeString("second");

  // byte array
  serializer.serializeUInt32(5);  // array size
  serializer.serialize(UINT8, Variant(uint8_t(0xAA)));
  serializer.serialize(UINT8, Variant(uint8_t(0xBB)));
  serializer.serialize(UINT8, Variant(uint8_t(0xCC)));
  serializer.serialize(UINT8, Variant(uint8_t(0xDD)));
  serializer.serialize(UINT8, Variant(uint8_t(0xEE)));

  // Get the serialized buffer
  const char* buffer_data = serializer.getBufferData();
  size_t buffer_size = serializer.getBufferSize();

  // Create a span from the buffer
  std::vector<uint8_t> buffer_copy(buffer_data, buffer_data + buffer_size);
  Span<const uint8_t> buffer_span(buffer_copy.data(), buffer_copy.size());

  // Deserialize the buffer
  NanoCDR_Deserializer deserializer;
  deserializer.init(buffer_span);

  // Verify deserialized values match original
  EXPECT_EQ(deserializer.deserialize(BOOL).convert<uint8_t>(),
            1);  // bool is uint8_t in ROS
  EXPECT_EQ(deserializer.deserialize(INT8).convert<int8_t>(), -42);
  EXPECT_EQ(deserializer.deserialize(UINT8).convert<uint8_t>(), 200);
  EXPECT_EQ(deserializer.deserialize(INT16).convert<int16_t>(), -1000);
  EXPECT_EQ(deserializer.deserialize(UINT16).convert<uint16_t>(), 50000);
  EXPECT_EQ(deserializer.deserialize(INT32).convert<int32_t>(), -100000);
  EXPECT_EQ(deserializer.deserialize(UINT32).convert<uint32_t>(), 3000000000);
  EXPECT_EQ(deserializer.deserialize(INT64).convert<int64_t>(), -9223372036854775807LL);
  EXPECT_EQ(deserializer.deserialize(UINT64).convert<uint64_t>(), 18446744073709551615ULL);
  EXPECT_FLOAT_EQ(deserializer.deserialize(FLOAT32).convert<float>(), 3.14159f);
  EXPECT_DOUBLE_EQ(deserializer.deserialize(FLOAT64).convert<double>(), 2.718281828);

  std::string str_value;
  deserializer.deserializeString(str_value);
  EXPECT_EQ(str_value, "Hello, ROS!");

  // Time
  EXPECT_EQ(deserializer.deserialize(UINT32).convert<uint32_t>(), 1234567890);
  EXPECT_EQ(deserializer.deserialize(UINT32).convert<uint32_t>(), 123456789);

  // Duration
  EXPECT_EQ(deserializer.deserialize(INT32).convert<int32_t>(), 3600);
  EXPECT_EQ(deserializer.deserialize(INT32).convert<int32_t>(), 500000000);

  // int32 array
  EXPECT_EQ(deserializer.deserializeUInt32(), 3);
  EXPECT_EQ(deserializer.deserialize(INT32).convert<int32_t>(), 10);
  EXPECT_EQ(deserializer.deserialize(INT32).convert<int32_t>(), 20);
  EXPECT_EQ(deserializer.deserialize(INT32).convert<int32_t>(), 30);

  // float64[3] fixed array
  EXPECT_DOUBLE_EQ(deserializer.deserialize(FLOAT64).convert<double>(), 1.1);
  EXPECT_DOUBLE_EQ(deserializer.deserialize(FLOAT64).convert<double>(), 2.2);
  EXPECT_DOUBLE_EQ(deserializer.deserialize(FLOAT64).convert<double>(), 3.3);

  // string array
  EXPECT_EQ(deserializer.deserializeUInt32(), 2);
  std::string str1, str2;
  deserializer.deserializeString(str1);
  deserializer.deserializeString(str2);
  EXPECT_EQ(str1, "first");
  EXPECT_EQ(str2, "second");

  // byte array
  EXPECT_EQ(deserializer.deserializeUInt32(), 5);
  EXPECT_EQ(deserializer.deserialize(UINT8).convert<uint8_t>(), 0xAA);
  EXPECT_EQ(deserializer.deserialize(UINT8).convert<uint8_t>(), 0xBB);
  EXPECT_EQ(deserializer.deserialize(UINT8).convert<uint8_t>(), 0xCC);
  EXPECT_EQ(deserializer.deserialize(UINT8).convert<uint8_t>(), 0xDD);
  EXPECT_EQ(deserializer.deserialize(UINT8).convert<uint8_t>(), 0xEE);

  // Verify all bytes have been consumed
  EXPECT_EQ(deserializer.bytesLeft(), 0);
}

TEST(NanoDeserializer, EmptyByteSequence) {
  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serializeUInt32(0);

  NanoCDR_Deserializer deserializer;
  deserializer.init(
      Span<const uint8_t>(reinterpret_cast<const uint8_t*>(serializer.getBufferData()), serializer.getBufferSize()));

  Span<const uint8_t> bytes;
  EXPECT_NO_THROW(bytes = deserializer.deserializeByteSequence());
  EXPECT_EQ(bytes.size(), 0u);
  EXPECT_EQ(deserializer.bytesLeft(), 0u);
}

TEST(ParserJson, LargeArrayShouldNotCorruptFollowingFields) {
  SKIP_WITHOUT_JSON();

  Parser parser("topic", ROSType("my_pkg/Test"), "uint8[] data\nuint32 tail\n");

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serializeUInt32(101);
  for (int i = 0; i < 101; i++) {
    serializer.serialize(UINT8, Variant(uint8_t(i)));
  }
  serializer.serialize(UINT32, Variant(uint32_t(42)));

  NanoCDR_Deserializer deserializer;
  std::string json;
  ASSERT_TRUE(parser.deserializeIntoJson(
      Span<const uint8_t>(reinterpret_cast<const uint8_t*>(serializer.getBufferData()), serializer.getBufferSize()),
      &json, &deserializer));

  EXPECT_NE(json.find("\"tail\":42"), std::string::npos);
}

TEST(ParserFlatMessage, LargeUint8ArrayShouldBeBlob) {
  Parser parser("topic", ROSType("my_pkg/Test"), "uint8[] data\n");
  parser.setMaxArrayPolicy(Parser::DISCARD_LARGE_ARRAYS, 100);
  parser.setBlobPolicy(Parser::STORE_BLOB_AS_COPY);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serializeUInt32(101);
  for (int i = 0; i < 101; i++) {
    serializer.serialize(UINT8, Variant(uint8_t(i)));
  }

  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  ASSERT_TRUE(parser.deserialize(
      Span<const uint8_t>(reinterpret_cast<const uint8_t*>(serializer.getBufferData()), serializer.getBufferSize()),
      &flat, &deserializer));

  EXPECT_EQ(flat.blob.size(), 1u);
  EXPECT_EQ(flat.value.size(), 0u);
}

TEST(ParserFlatMessage, HighBitSequenceLengthShouldThrowNotLeak) {
  // Declared length 0x80000000 wraps negative as int32_t, so the element loop
  // used to run zero times and "after" got read from what should have been
  // sequence element bytes. Must throw instead of silently returning 42.
  Parser parser("topic", ROSType("my_pkg/Test"), "uint32[] samples\nuint32 after\n");

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serializeUInt32(0x80000000);
  serializer.serialize(UINT32, Variant(uint32_t(42)));

  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  auto buffer =
      Span<const uint8_t>(reinterpret_cast<const uint8_t*>(serializer.getBufferData()), serializer.getBufferSize());

  EXPECT_THROW(parser.deserialize(buffer, &flat, &deserializer), std::runtime_error);

  for (const auto& kv : flat.value) {
    EXPECT_NE(kv.second.convert<uint32_t>(), 42u) << kv.first.toStdString();
  }
}

TEST(ParserJson, NegativeInt8ShouldNotAbort) {
  SKIP_WITHOUT_JSON();

  ASSERT_EXIT(
      {
        Parser parser("topic", ROSType("my_pkg/Test"), "int8 value\n");
        NanoCDR_Serializer serializer;
        parser.serializeFromJson(R"({"value":-1})", &serializer);

        NanoCDR_Deserializer deserializer;
        deserializer.init(Span<const uint8_t>(
            reinterpret_cast<const uint8_t*>(serializer.getBufferData()), serializer.getBufferSize()));
        const auto decoded = deserializer.deserialize(INT8).convert<int8_t>();
        if (decoded != -1) {
          std::_Exit(2);
        }
        std::_Exit(0);
      },
      ::testing::ExitedWithCode(0), "");
}

TEST(ParserJson, OmittedBoolShouldDefaultToFalse) {
  SKIP_WITHOUT_JSON();

  ASSERT_EXIT(
      {
        Parser parser("topic", ROSType("my_pkg/Test"), "bool flag\n");
        NanoCDR_Serializer serializer;
        parser.serializeFromJson("{}", &serializer);

        NanoCDR_Deserializer deserializer;
        deserializer.init(Span<const uint8_t>(
            reinterpret_cast<const uint8_t*>(serializer.getBufferData()), serializer.getBufferSize()));
        const auto decoded = deserializer.deserialize(BOOL).convert<uint8_t>();
        if (decoded != 0) {
          std::_Exit(2);
        }
        std::_Exit(0);
      },
      ::testing::ExitedWithCode(0), "");
}

TEST(ParserJson, MalformedJsonShouldNotAbort) {
  SKIP_WITHOUT_JSON();

  ASSERT_EXIT(
      {
        Parser parser("topic", ROSType("my_pkg/Test"), "uint32 value\n");
        NanoCDR_Serializer serializer;
        try {
          parser.serializeFromJson("{", &serializer);
        } catch (...) {
          std::_Exit(0);
        }
        std::_Exit(0);
      },
      ::testing::ExitedWithCode(0), "");
}

TEST(Msgpack, LargeInputShouldNotCrash) {
  ASSERT_EXIT(
      {
        FlatMessage flat;
        flat.value.reserve(200000);
        for (int i = 0; i < 200000; i++) {
          flat.value.emplace_back(FieldLeaf(), Variant(int64_t(i)));
        }

        std::vector<uint8_t> msgpack;
        convertToMsgpack(flat, msgpack);
        if (msgpack.empty()) {
          std::_Exit(2);
        }
        std::_Exit(0);
      },
      ::testing::ExitedWithCode(0), "");
}

TEST(Msgpack, DirectWriterMatchesTwoStep) {
  const char* def =
      "uint32 seq\n"
      "float64 value\n"
      "string name\n"
      "uint8[3] data\n";

  Parser parser("topic", ROSType("my_pkg/Test"), def);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(UINT32, Variant(uint32_t(42)));
  serializer.serialize(FLOAT64, Variant(3.14));
  serializer.serializeString("hello");
  serializer.serialize(UINT8, Variant(uint8_t(1)));
  serializer.serialize(UINT8, Variant(uint8_t(2)));
  serializer.serialize(UINT8, Variant(uint8_t(3)));

  auto buffer =
      Span<const uint8_t>(reinterpret_cast<const uint8_t*>(serializer.getBufferData()), serializer.getBufferSize());

  // Two-step: deserialize + convertToMsgpack
  FlatMessage flat;
  NanoCDR_Deserializer deser1;
  parser.deserialize(buffer, &flat, &deser1);
  std::vector<uint8_t> msgpack_twostep;
  convertToMsgpack(flat, msgpack_twostep);

  // Direct: deserializeToMsgpack
  NanoCDR_Deserializer deser2;
  std::vector<uint8_t> msgpack_direct;
  deserializeToMsgpack(parser, buffer, &deser2, msgpack_direct);

  ASSERT_FALSE(msgpack_twostep.empty());
  ASSERT_FALSE(msgpack_direct.empty());
  EXPECT_EQ(msgpack_twostep, msgpack_direct);
}

TEST(ROSDeserializer, UnsupportedTypeShouldThrow) {
  ROS_Deserializer deserializer;
  std::vector<uint8_t> buffer(1, 0);
  deserializer.init(Span<const uint8_t>(buffer.data(), buffer.size()));

  EXPECT_THROW(deserializer.deserialize(OTHER), std::runtime_error);
}

// String values are read into one buffer reused by every walk. Each message must
// still yield exactly its own strings: long after short, short after long, empty,
// and several per message.
TEST(ParserFlatMessage, StringsAreExactAcrossMessages) {
  Parser parser("topic", ROSType("my_pkg/Test"), "string a\nuint32 n\nstring b\nstring[] c\n");
  const std::vector<std::vector<std::string>> messages = {
      {"short", "a string well beyond the small string buffer", "x", ""},
      {"", "tiny", "another string long enough to live on the heap", "y"},
      {"a third string, long enough to need the heap again", "", "", ""},
  };
  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  for (const auto& m : messages) {
    NanoCDR_Serializer serializer;
    serializer.reset();
    serializer.serializeString(m[0]);
    serializer.serialize(UINT32, Variant(uint32_t(7)));
    serializer.serializeString(m[1]);
    serializer.serializeUInt32(2);
    serializer.serializeString(m[2]);
    serializer.serializeString(m[3]);
    ASSERT_TRUE(parser.deserialize(
        Span<const uint8_t>(reinterpret_cast<const uint8_t*>(serializer.getBufferData()), serializer.getBufferSize()),
        &flat, &deserializer));
    ASSERT_EQ(flat.value.size(), 5u);
    EXPECT_EQ(flat.value[0].second.extract<std::string>(), m[0]);
    EXPECT_EQ(flat.value[1].second.convert<uint32_t>(), 7u);
    EXPECT_EQ(flat.value[2].second.extract<std::string>(), m[1]);
    EXPECT_EQ(flat.value[3].second.extract<std::string>(), m[2]);
    EXPECT_EQ(flat.value[4].second.extract<std::string>(), m[3]);
  }
}

// A writer may walk another message while it holds the string it was given.
TEST(ParserFlatMessage, NestedWalkKeepsTheOuterString) {
  struct NestingWriter : MessageWriter {
    std::function<void()> nested;
    std::vector<std::string> strings;
    void writeValue(const FieldLeaf&, const Variant&) override {}
    void writeEnum(const FieldLeaf&, int32_t, const std::string&) override {}
    void writeString(const FieldLeaf&, const std::string& value) override {
      if (nested) {
        nested();
      }
      strings.push_back(value);
    }
  };
  const auto message = [](const std::string& a, const std::string& b) {
    NanoCDR_Serializer serializer;
    serializer.serializeString(a);
    serializer.serializeString(b);
    const auto* data = reinterpret_cast<const uint8_t*>(serializer.getBufferData());
    return std::vector<uint8_t>(data, data + serializer.getBufferSize());
  };
  Parser parser("topic", ROSType("my_pkg/Test"), "string a\nstring b\n");
  const std::string long_a(100, 'a');
  const std::string long_b(200, 'b');
  const auto outer = message(long_a, "short");
  const auto inner = message(long_b, std::string(5000, 'c'));

  NestingWriter outer_writer, inner_writer;
  outer_writer.nested = [&]() {
    NanoCDR_Deserializer deserializer;
    parser.walkSchema(Span<const uint8_t>(inner.data(), inner.size()), &deserializer, &inner_writer);
  };
  NanoCDR_Deserializer deserializer;
  for (int i = 0; i < 2; i++) {  // the second time the buffers are warm
    outer_writer.strings.clear();
    ASSERT_TRUE(parser.walkSchema(Span<const uint8_t>(outer.data(), outer.size()), &deserializer, &outer_writer));
    EXPECT_EQ(outer_writer.strings, (std::vector<std::string>{long_a, "short"}));
  }
  ASSERT_EQ(inner_writer.strings.size(), 8u);  // 2 strings, 2 calls of writeString(), 2 rounds
  EXPECT_EQ(inner_writer.strings[2], long_b);
}

// The padding before an aligned value must be inside the buffer too: stepping over it unchecked
// wrapped the size of what is left, and the value was then read past the end of the message.
TEST(NanoDeserializer, PaddingPastTheEndShouldThrow) {
  const std::pair<BuiltinType, size_t> types[] = {{UINT16, 2}, {UINT32, 4}, {FLOAT32, 4}, {INT64, 8}, {FLOAT64, 8}};
  for (const auto& [type, width] : types) {
    for (size_t size = 1; size < 2 * width; size++) {
      std::vector<uint8_t> buffer(4 + size, 0);  // header, one byte, then padding and value cut at `size`
      buffer[1] = 1;
      buffer.shrink_to_fit();
      NanoCDR_Deserializer deserializer;
      deserializer.init(Span<const uint8_t>(buffer.data(), buffer.size()));
      (void)deserializer.deserialize(UINT8);
      EXPECT_THROW((void)deserializer.deserialize(type), std::runtime_error) << toStr(type) << ", " << size << " bytes";
      EXPECT_LE(deserializer.bytesLeft(), size);
    }
  }
}

TEST(NanoDecoder, TakeValues) {
  const std::vector<uint8_t> buffer = {0, 1, 0, 0, 7, 0, 0, 0, 1, 0, 0, 0, 2, 0, 0, 0};
  nanocdr::Decoder decoder(nanocdr::ConstBuffer(buffer.data(), buffer.size()));
  uint8_t byte = 0;
  decoder.decode(byte);
  EXPECT_EQ(byte, 7);

  const auto left = [&] { return decoder.currentBuffer().size(); };
  EXPECT_NE(decoder.take(4, 0), nullptr);
  EXPECT_EQ(left(), 11u);  // no values, no padding
  EXPECT_EQ(decoder.take(4, 3), nullptr);
  EXPECT_EQ(decoder.take(8, UINT32_MAX), nullptr);
  EXPECT_EQ(left(), 11u);  // refused: it did not move

  const uint8_t* values = decoder.take(4, 2);
  ASSERT_NE(values, nullptr);
  EXPECT_EQ(decoder.load<uint32_t>(values), 1u);
  EXPECT_EQ(decoder.load<uint32_t>(values + 4), 2u);
  EXPECT_EQ(left(), 0u);
}

TEST(Msgpack, RefusedMessageIsNotTheOneBefore) {
  Parser parser("t", ROSType("p/T"), "int32 a\nint32 b\n");
  const std::vector<uint8_t> buffer = {0, 1, 0, 0, 1, 0, 0, 0, 2, 0, 0, 0};
  std::vector<uint8_t> output;
  for (const size_t size : {buffer.size(), buffer.size() - 1}) {
    MsgpackMessageWriter writer(&output);
    NanoCDR_Deserializer deserializer;
    const Span<const uint8_t> message(buffer.data(), size);
    if (size == buffer.size()) {
      ASSERT_TRUE(parser.walkSchema(message, &deserializer, &writer));
      EXPECT_EQ(output[0], 0x82);  // a map of 2 values
    } else {
      EXPECT_THROW(parser.walkSchema(message, &deserializer, &writer), std::runtime_error);
      EXPECT_EQ(output[0], 0);
    }
  }
}

TEST(ParserFlatMessage, CustomDeserializerIsAskedForTheDeclaredTypes) {
  struct Recorder : NanoCDR_Deserializer {
    std::vector<BuiltinType> types;
    Variant deserialize(BuiltinType type) override {
      types.push_back(type);
      return NanoCDR_Deserializer::deserialize(type);
    }
  };
  Parser parser("t", ROSType("p/T"), "byte a\nuint8 b\nuint8 c\nbyte[2] d\nchar e\n");
  const std::vector<uint8_t> buffer = {0, 1, 0, 0, 1, 2, 3, 4, 5, 6};
  Recorder deserializer;
  FlatMessage flat;
  ASSERT_TRUE(parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer));
  EXPECT_EQ(deserializer.types, (std::vector<BuiltinType>{BYTE, UINT8, UINT8, BYTE, BYTE, CHAR}));
}

TEST(ParserFlatMessage, ReusedMessageChangesTypes) {
  // The entries of a FlatMessage are overwritten: a string by a number, and the other way around
  Parser text("t", ROSType("p/Text"), "string a\nstring b\n");
  Parser number("n", ROSType("p/Number"), "int32 a\nint32 b\n");
  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  for (int i = 0; i < 3; i++) {
    NanoCDR_Serializer strings;
    strings.serializeString(i == 1 ? "longer than before" : "one");
    strings.serializeString("");
    ASSERT_TRUE(text.deserialize(
        Span<const uint8_t>(reinterpret_cast<const uint8_t*>(strings.getBufferData()), strings.getBufferSize()), &flat,
        &deserializer));
    EXPECT_EQ(flat.value[0].second.extract<std::string>(), i == 1 ? "longer than before" : "one");
    EXPECT_EQ(flat.value[1].second.extract<std::string>(), "");

    NanoCDR_Serializer numbers;
    numbers.serialize(INT32, Variant(int32_t(-5)));
    numbers.serialize(INT32, Variant(int32_t(i)));
    ASSERT_TRUE(number.deserialize(
        Span<const uint8_t>(reinterpret_cast<const uint8_t*>(numbers.getBufferData()), numbers.getBufferSize()), &flat,
        &deserializer));
    EXPECT_EQ(flat.value[0].second.convert<int32_t>(), -5);
    EXPECT_EQ(flat.value[1].second.convert<int32_t>(), i);
  }
}

TEST(NanoDeserializer, JumpPastTheEndShouldThrow) {
  const std::vector<uint8_t> buffer = {0, 1, 0, 0, 7, 8};
  NanoCDR_Deserializer deserializer;
  deserializer.init(Span<const uint8_t>(buffer.data(), buffer.size()));
  EXPECT_THROW(deserializer.jump(3), std::runtime_error);
  EXPECT_EQ(deserializer.bytesLeft(), 2u);
  EXPECT_NO_THROW(deserializer.jump(2));
  EXPECT_EQ(deserializer.bytesLeft(), 0u);
}

// It returned a span that went past the end of the message.
TEST(NanoDeserializer, CutByteSequenceShouldThrow) {
  const std::vector<uint8_t> whole = {0, 1, 0, 0, 5, 0, 0, 0, 'a', 'b', 'c', 'd', 'e'};
  for (size_t size = 4; size <= whole.size(); size++) {
    const std::vector<uint8_t> buffer(whole.begin(), whole.begin() + size);
    NanoCDR_Deserializer deserializer;
    deserializer.init(Span<const uint8_t>(buffer.data(), buffer.size()));
    if (size < whole.size()) {
      EXPECT_THROW((void)deserializer.deserializeByteSequence(), std::runtime_error) << size << " bytes";
    } else {
      const auto bytes = deserializer.deserializeByteSequence();
      EXPECT_EQ(std::string(bytes.begin(), bytes.end()), "abcde");
      EXPECT_EQ(deserializer.bytesLeft(), 0u);
    }
  }
}

TEST(ParserFlatMessage, MessageCutAtAnyLengthShouldThrow) {
  const char* def =
      "uint8 flag\n"
      "float64 value\n"
      "string name\n"
      "uint16[] shorts\n"
      "geometry_msgs/Point[] points\n"
      "uint8 last\n"
      "uint32 tail\n"
      "================================================================================\n"
      "MSG: geometry_msgs/Point\n"
      "float64 x\n"
      "float64 y\n"
      "float64 z\n";
  Parser parser("topic", ROSType("my_pkg/Test"), def);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(UINT8, Variant(uint8_t(1)));
  serializer.serialize(FLOAT64, Variant(3.14));
  serializer.serializeString("hello");
  serializer.serializeUInt32(3);
  for (int i = 0; i < 3; i++) {
    serializer.serialize(UINT16, Variant(uint16_t(i)));
  }
  serializer.serializeUInt32(2);
  for (int i = 0; i < 6; i++) {
    serializer.serialize(FLOAT64, Variant(double(i)));
  }
  serializer.serialize(UINT8, Variant(uint8_t(2)));
  serializer.serialize(UINT32, Variant(uint32_t(42)));

  const auto* data = reinterpret_cast<const uint8_t*>(serializer.getBufferData());
  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  for (size_t size = 0; size < serializer.getBufferSize(); size++) {
    // A copy of its own, so that AddressSanitizer sees a read past the cut.
    const std::vector<uint8_t> cut(data, data + size);
    EXPECT_THROW(
        parser.deserialize(Span<const uint8_t>(cut.data(), cut.size()), &flat, &deserializer), std::runtime_error)
        << size << " bytes";
  }
  EXPECT_TRUE(parser.deserialize(Span<const uint8_t>(data, serializer.getBufferSize()), &flat, &deserializer));
  EXPECT_EQ(flat.value.back().second.convert<uint32_t>(), 42u);
}

// Any non-zero byte is true. Copying the byte into a C++ bool is undefined unless it is 0 or 1.
TEST(NanoDeserializer, BoolFromAnyByte) {
  const std::vector<uint8_t> buffer = {0, 1, 0, 0, 0, 1, 2, 255};
  NanoCDR_Deserializer deserializer;
  deserializer.init(Span<const uint8_t>(buffer.data(), buffer.size()));
  for (const bool expected : {false, true, true, true}) {
    const Variant value = deserializer.deserialize(BOOL);
    EXPECT_EQ(value.getTypeID(), BOOL);
    EXPECT_EQ(value.extract<bool>(), expected);
    EXPECT_EQ(value.convert<uint8_t>(), expected ? 1 : 0);
  }
}

TEST(ROSDeserializer, BoolFromAnyByte) {
  const std::vector<uint8_t> buffer = {0, 1, 2, 255};
  ROS_Deserializer deserializer;
  deserializer.init(Span<const uint8_t>(buffer.data(), buffer.size()));
  for (const bool expected : {false, true, true, true}) {
    const Variant value = deserializer.deserialize(BOOL);
    EXPECT_EQ(value.getTypeID(), BOOL);
    EXPECT_EQ(value.extract<bool>(), expected);
    EXPECT_EQ(value.convert<uint8_t>(), expected ? 1 : 0);
  }
  EXPECT_THROW((void)deserializer.deserialize(BOOL), std::runtime_error);
}

// The presence flag of an optional member in XCDR2 is read as a bool as well.
TEST(NanoDecoder, OptionalPresenceFromAnyByte) {
  const std::vector<uint8_t> buffer = {0, 7, 0, 0, 0, 1, 2, 255};
  nanocdr::Decoder decoder(nanocdr::ConstBuffer(buffer.data(), buffer.size()), nanocdr::CdrVersion::XCDRv2);
  for (const bool expected : {false, true, true, true}) {
    EXPECT_EQ(decoder.hasMember(), expected);
  }
}

TEST(NanoSerializer, StringsAreNullTerminated) {
  NanoCDR_Serializer serializer;
  serializer.serializeString("abc");

  const auto* data = reinterpret_cast<const uint8_t*>(serializer.getBufferData());
  const size_t size = serializer.getBufferSize();
  // 4-byte encapsulation header, 4-byte length that counts the terminator, "abc\0".
  ASSERT_EQ(size, 12u);
  ASSERT_EQ(data[4], 4u);
  ASSERT_EQ(data[5], 0u);
  ASSERT_EQ(data[6], 0u);
  ASSERT_EQ(data[7], 0u);
  EXPECT_EQ(data[8], 'a');
  EXPECT_EQ(data[9], 'b');
  EXPECT_EQ(data[10], 'c');
  EXPECT_EQ(data[11], '\0');

  NanoCDR_Deserializer deserializer;
  deserializer.init(Span<const uint8_t>(data, size));
  std::string value;
  deserializer.deserializeString(value);
  EXPECT_EQ(value, "abc");
  EXPECT_EQ(deserializer.bytesLeft(), 0u);
}
