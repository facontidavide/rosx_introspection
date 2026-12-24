// Fixed-size elements that nobody reads are stepped over instead of being read one by one.

#include <gtest/gtest.h>

#include "rosx_introspection/contrib/nanocdr.hpp"
#include "rosx_introspection/flat_message_writer.hpp"
#include "rosx_introspection/msgpack_message_writer.hpp"
#include "walk_support.hpp"

using namespace RosMsgParser;
using namespace RosMsgParser::test;

namespace {

const std::string kSeparator = "================================================================================\n";
const std::string kPoint = kSeparator + "MSG: geometry_msgs/Point\nfloat64 x\nfloat64 y\nfloat64 z\n";
const std::string kColor = kSeparator + "MSG: std_msgs/ColorRGBA\nfloat32 r\nfloat32 g\nfloat32 b\nfloat32 a\n";

WalkOptions CountOnly(uint64_t* skipped) {
  WalkOptions options;
  options.on_sequence = [](const FieldLeaf&, uint32_t) { return SequenceAction::COUNT_ONLY; };
  options.skipped_elements = skipped;
  return options;
}

void ExpectSameAsOneByOne(
    const Parser& parser, Span<const uint8_t> buffer, WalkOptions options, uint64_t expected_skipped,
    const std::string& what = {}) {
  uint64_t skipped = 0;
  options.skipped_elements = &skipped;
  NanoCDR_Deserializer deserializer;
  const WalkResult result = Walk(parser, buffer, deserializer, options);
  EXPECT_EQ(skipped, expected_skipped) << what;

  skipped = 0;
  OneByOneDeserializer one_by_one;
  EXPECT_EQ(result, Walk(parser, buffer, one_by_one, options)) << what;
  EXPECT_EQ(skipped, 0u);
}

// "lead" (if any) moves the doubles: 4 bytes of padding before the first one, or none.
std::vector<uint8_t> Doubles(bool lead, int count) {
  NanoCDR_Serializer serializer;
  if (lead) {
    serializer.serializeUInt32(1);
  }
  serializer.serializeUInt32(count);
  for (int i = 0; i < count; i++) {
    serializer.serialize(FLOAT64, Variant(double(i)));
  }
  serializer.serializeUInt32(42);
  return Bytes(serializer);
}

// Padding only before the first point.
const std::string kMarker =
    "geometry_msgs/Point[] points\nstd_msgs/ColorRGBA[] colors\nstring text\nuint32 tail\n" + kPoint + kColor;

std::vector<uint8_t> Marker(int points, int colors) {
  NanoCDR_Serializer serializer;
  serializer.serializeUInt32(points);
  for (int i = 0; i < 3 * points; i++) {
    serializer.serialize(FLOAT64, Variant(double(i)));
  }
  serializer.serializeUInt32(colors);
  for (int i = 0; i < 4 * colors; i++) {
    serializer.serialize(FLOAT32, Variant(float(i)));
  }
  serializer.serializeString("my label");
  serializer.serializeUInt32(42);
  return Bytes(serializer);
}

}  // namespace

TEST(SkipElements, DiscardedArrayOfBuiltins) {
  for (const bool lead : {false, true}) {
    Parser parser("t", ROSType("p/M"), std::string(lead ? "uint32 lead\n" : "") + "float64[] data\nuint32 tail\n");
    const auto buffer = Doubles(lead, 150);

    ExpectSameAsOneByOne(parser, buffer, {}, 150);
    NanoCDR_Deserializer deserializer;
    const auto result = Walk(parser, buffer, deserializer);
    EXPECT_FALSE(result.complete);
    EXPECT_EQ(result.bytes_left, 0u);
    ASSERT_GE(result.events.size(), 2u);
    EXPECT_EQ(result.events[result.events.size() - 2], "t/tail = UINT32:42");

    // The first 100 are kept, the rest is stepped over.
    parser.setMaxArrayPolicy(Parser::KEEP_LARGE_ARRAYS, 100);
    ExpectSameAsOneByOne(parser, buffer, {}, 50);

    // Nothing is discarded, nothing is stepped over.
    parser.setMaxArrayPolicy(Parser::DISCARD_LARGE_ARRAYS, 150);
    ExpectSameAsOneByOne(parser, buffer, {}, 0);
  }
}

TEST(SkipElements, DiscardedStructsKeepTheirEvents) {
  Parser parser("t", ROSType("p/M"), "geometry_msgs/Point[] points\nuint32 tail\n" + kPoint);
  NanoCDR_Serializer serializer;
  serializer.serializeUInt32(150);
  for (int i = 0; i < 450; i++) {
    serializer.serialize(FLOAT64, Variant(double(i)));
  }
  serializer.serializeUInt32(42);
  const auto buffer = Bytes(serializer);

  ExpectSameAsOneByOne(parser, buffer, {}, 0);
  NanoCDR_Deserializer deserializer;
  EXPECT_EQ(Walk(parser, buffer, deserializer).events.size(), 2 * 150u + 2);
}

TEST(SkipElements, CountOnlyStructs) {
  Parser parser("t", ROSType("p/M"), kMarker);
  const auto buffer = Marker(3, 5);
  ExpectSameAsOneByOne(parser, buffer, CountOnly(nullptr), 8);

  std::vector<std::string> asked;
  WalkOptions options;
  options.on_sequence = [&](const FieldLeaf& leaf, uint32_t count) {
    asked.push_back(leaf.toStdString() + " " + std::to_string(count));
    return leaf.node->value()->name() == "points" ? SequenceAction::COUNT_ONLY : SequenceAction::VISIT;
  };
  NanoCDR_Deserializer deserializer;
  auto result = Walk(parser, Marker(3, 1), deserializer, options);
  EXPECT_TRUE(result.complete);
  EXPECT_EQ(result.bytes_left, 0u);
  const std::vector<std::string> events = {
      "begin colors",
      "t/colors[0]/r = FLOAT32:0",
      "t/colors[0]/g = FLOAT32:1",
      "t/colors[0]/b = FLOAT32:2",
      "t/colors[0]/a = FLOAT32:3",
      "end",
      "t/text = 'my label'",
      "t/tail = UINT32:42",
      "finish"};
  EXPECT_EQ(result.events, events);
  EXPECT_EQ(asked, (std::vector<std::string>{"t/points[] 3", "t/colors[] 1"}));

  // Zero is a count as any other, and consumes no padding.
  asked.clear();
  result = Walk(parser, Marker(0, 0), deserializer, options);
  EXPECT_EQ(result.bytes_left, 0u);
  EXPECT_EQ(result.events.size(), 3u);
  EXPECT_EQ(asked, (std::vector<std::string>{"t/points[] 0", "t/colors[] 0"}));
}

TEST(SkipElements, ZeroElementsConsumeNoPadding) {
  Parser parser("t", ROSType("p/M"), "geometry_msgs/Point[] points\nuint8 next\nfloat64[] data\nuint8 last\n" + kPoint);
  const std::vector<uint8_t> buffer = {0, 1, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 8};
  ExpectSameAsOneByOne(parser, buffer, CountOnly(nullptr), 0);
  NanoCDR_Deserializer deserializer;
  EXPECT_EQ(
      Walk(parser, buffer, deserializer, CountOnly(nullptr)).events,
      (std::vector<std::string>{"t/next = UINT8:7", "t/last = UINT8:8", "finish"}));
}

// A structure of values of one width, nested and in fixed-size arrays, is packed too.
TEST(SkipElements, NestedElements) {
  Parser parser(
      "t", ROSType("p/M"),
      "p/Pair[] pairs\nuint16 tail\n" + kSeparator + "MSG: p/Pair\nint32 CONSTANT=3\np/Half[2] halves\nuint16 last\n" +
          kSeparator + "MSG: p/Half\nint16[3] a\nuint16 b\n");
  NanoCDR_Serializer serializer;
  serializer.serializeUInt32(7);
  for (int i = 0; i < 7 * 9 + 1; i++) {
    serializer.serialize(UINT16, Variant(uint16_t(i)));
  }
  const auto buffer = Bytes(serializer);
  ExpectSameAsOneByOne(parser, buffer, CountOnly(nullptr), 7);
  NanoCDR_Deserializer deserializer;
  EXPECT_EQ(
      Walk(parser, buffer, deserializer, CountOnly(nullptr)).events,
      (std::vector<std::string>{"t/tail = UINT16:63", "finish"}));
}

// Elements whose size does not follow from the schema are walked, without events.
TEST(SkipElements, OtherElementsAreWalkedInSilence) {
  const std::string e = kSeparator + "MSG: p/E\n";
  const std::pair<std::string, std::function<void(Serializer&)>> elements[] = {
      {"p/E[] v\nuint32 tail\n" + e + "float64 a\nfloat32 b\n",
       [](Serializer& s) {
         s.serialize(FLOAT64, Variant(1.0));
         s.serialize(FLOAT32, Variant(2.0f));
       }},
      {"p/E[] v\nuint32 tail\n" + e + "uint32 a\nuint32[] b\n",
       [](Serializer& s) {
         s.serializeUInt32(5);
         s.serializeUInt32(2);
         s.serializeUInt32(6);
         s.serializeUInt32(7);
       }},
      {"p/E[] v\nuint32 tail\n" + e + "string a\n", [](Serializer& s) { s.serializeString("abc"); }},
      {"p/E[] v\nuint32 tail\n" + e + "string<=5 a\n", [](Serializer& s) { s.serializeString("abc"); }},
      {"string[] v\nuint32 tail\n", [](Serializer& s) { s.serializeString("abcde"); }},
      {"time[] v\nuint32 tail\n",
       [](Serializer& s) {
         s.serializeUInt32(1);
         s.serializeUInt32(2);
       }},
      {"p/E[] v\nuint32 tail\n" + e + "duration a\n",
       [](Serializer& s) {
         s.serializeUInt32(1);
         s.serializeUInt32(2);
       }},
  };
  for (const auto& [definition, write] : elements) {
    Parser parser("t", ROSType("p/M"), definition);
    NanoCDR_Serializer serializer;
    serializer.serializeUInt32(3);
    for (int i = 0; i < 3; i++) {
      write(serializer);
    }
    serializer.serializeUInt32(42);
    const auto buffer = Bytes(serializer);
    // Only the uint32[2] inside each element of the second definition can be skipped.
    const uint64_t inner = definition.find("uint32[] b") != std::string::npos ? 3 * 2 : 0;
    ExpectSameAsOneByOne(parser, buffer, CountOnly(nullptr), inner, definition);
    NanoCDR_Deserializer deserializer;
    EXPECT_EQ(
        Walk(parser, buffer, deserializer, CountOnly(nullptr)).events,
        (std::vector<std::string>{"t/tail = UINT32:42", "finish"}))
        << definition;
  }
}

TEST(SkipElements, TheCallbackIsAskedOncePerSequenceThatReachesTheWriter) {
  Parser parser(
      "t", ROSType("p/M"),
      "p/E[] v\nuint8[] bytes\n" + kSeparator + "MSG: p/E\nuint32[] a\nuint32[2] fixed\nuint32[<=4] b\n");
  parser.setMaxArrayPolicy(Parser::DISCARD_LARGE_ARRAYS, 2);
  const auto message = [](int count) {
    NanoCDR_Serializer serializer;
    serializer.serializeUInt32(count);
    for (int i = 0; i < count; i++) {
      serializer.serializeUInt32(1);
      serializer.serializeUInt32(10);
      serializer.serializeUInt32(20);
      serializer.serializeUInt32(21);
      serializer.serializeUInt32(0);
    }
    serializer.serializeUInt32(5);
    for (int i = 0; i < 5; i++) {
      serializer.serialize(UINT8, Variant(uint8_t('a' + i)));
    }
    return Bytes(serializer);
  };
  std::vector<std::string> asked;
  std::string count_only;
  WalkOptions options;
  options.on_sequence = [&](const FieldLeaf& leaf, uint32_t count) {
    asked.push_back(leaf.toStdString() + " " + std::to_string(count));
    return leaf.node->value()->name() == count_only ? SequenceAction::COUNT_ONLY : SequenceAction::VISIT;
  };
  NanoCDR_Deserializer deserializer;
  Walk(parser, message(2), deserializer, options);
  EXPECT_EQ(
      asked, (std::vector<std::string>{
                 "t/v[] 2", "t/v[0]/a[] 1", "t/v[0]/b[] 0", "t/v[1]/a[] 1", "t/v[1]/b[] 0", "t/bytes[] 5"}));

  // Not inside a sequence that is only counted, nor inside one that is discarded.
  const std::vector<std::string> outer_only = {"t/v[] 3", "t/bytes[] 5"};
  asked.clear();
  Walk(parser, message(3), deserializer, options);
  EXPECT_EQ(asked, outer_only);
  asked.clear();
  count_only = "v";
  auto result = Walk(parser, message(3), deserializer, options);
  EXPECT_EQ(asked, outer_only);
  EXPECT_EQ(result.events, (std::vector<std::string>{"t/bytes[0] = blob:abcde", "finish"}));
  EXPECT_TRUE(result.complete);

  // A blob is an event of the elements.
  count_only = "bytes";
  result = Walk(parser, message(0), deserializer, options);
  EXPECT_EQ(result.events, (std::vector<std::string>{"finish"}));
  EXPECT_EQ(result.bytes_left, 0u);
}

// Elements that were not wanted are not reported as missing. Those that were discarded still are.
TEST(SkipElements, CountOnlyAboveTheMaximumSize) {
  Parser parser(
      "t", ROSType("p/M"),
      "geometry_msgs/Point[] points\np/E[] walked\nuint32[] visited\nuint32 tail\n" + kPoint + kSeparator +
          "MSG: p/E\nstring name\nuint32[101] values\n");
  const auto message = [](uint32_t points, uint32_t visited) {
    NanoCDR_Serializer serializer;
    serializer.serializeUInt32(points);
    for (uint32_t i = 0; i < 3 * points; i++) {
      serializer.serialize(FLOAT64, Variant(double(i)));
    }
    serializer.serializeUInt32(1);
    serializer.serializeString("name");
    for (uint32_t i = 0; i < 101; i++) {
      serializer.serializeUInt32(i);
    }
    serializer.serializeUInt32(visited);
    for (uint32_t i = 0; i < visited; i++) {
      serializer.serializeUInt32(i);
    }
    serializer.serializeUInt32(42);
    return Bytes(serializer);
  };

  std::vector<uint32_t> counts;
  WalkOptions options;
  options.on_sequence = [&](const FieldLeaf& leaf, uint32_t count) {
    counts.push_back(count);
    return leaf.node->value()->name() == "visited" ? SequenceAction::VISIT : SequenceAction::COUNT_ONLY;
  };
  NanoCDR_Deserializer deserializer;
  auto buffer = message(70000, 2);
  auto result = Walk(parser, buffer, deserializer, options);
  EXPECT_TRUE(result.complete);
  EXPECT_EQ(counts, (std::vector<uint32_t>{70000, 1, 2}));
  EXPECT_EQ(
      result.events,
      (std::vector<std::string>{"t/visited[0] = UINT32:0", "t/visited[1] = UINT32:1", "t/tail = UINT32:42", "finish"}));
  // The points, and the uint32[101] of the element that is walked for its string.
  ExpectSameAsOneByOne(parser, buffer, options, 70000 + 101);

  buffer = message(70000, 101);
  result = Walk(parser, buffer, deserializer, options);
  EXPECT_FALSE(result.complete);
  EXPECT_EQ(result.events, (std::vector<std::string>{"t/tail = UINT32:42", "finish"}));
  ExpectSameAsOneByOne(parser, buffer, options, 70000 + 101 + 101);

  // Without options nothing changes.
  EXPECT_FALSE(Walk(parser, message(1, 2), deserializer).complete);
}

// What was discarded before a COUNT_ONLY sequence is still reported after it.
TEST(SkipElements, CountOnlyAfterADiscardedArray) {
  Parser parser("t", ROSType("p/M"), "float64[] data\ngeometry_msgs/Point[] points\nuint32 tail\n" + kPoint);
  for (const uint32_t doubles : {101u, 2u}) {
    NanoCDR_Serializer serializer;
    serializer.serializeUInt32(doubles);
    for (uint32_t i = 0; i < doubles; i++) {
      serializer.serialize(FLOAT64, Variant(double(i)));
    }
    serializer.serializeUInt32(200);
    for (int i = 0; i < 600; i++) {
      serializer.serialize(FLOAT64, Variant(double(i)));
    }
    serializer.serializeUInt32(42);
    WalkOptions options;
    options.on_sequence = [](const FieldLeaf& leaf, uint32_t) {
      return leaf.node->value()->name() == "points" ? SequenceAction::COUNT_ONLY : SequenceAction::VISIT;
    };
    NanoCDR_Deserializer deserializer;
    EXPECT_EQ(Walk(parser, Bytes(serializer), deserializer, options).complete, doubles == 2);
  }
}

// COUNT_ONLY wins over the option that hands byte sequences to writeBlob().
TEST(SkipElements, CountOnlyWinsOverTheBlobThreshold) {
  Parser parser("t", ROSType("p/M"), "uint8[] a\nuint8[] b\nuint32 tail\n");
  parser.setByteSequenceBlobThreshold(0);
  NanoCDR_Serializer serializer;
  for (int i = 0; i < 2; i++) {
    serializer.serializeUInt32(3);
    for (const char c : {'x', 'y', 'z'}) {
      serializer.serialize(UINT8, Variant(uint8_t(c)));
    }
  }
  serializer.serializeUInt32(42);
  WalkOptions options;
  options.on_sequence = [](const FieldLeaf& leaf, uint32_t) {
    return leaf.node->value()->name() == "a" ? SequenceAction::COUNT_ONLY : SequenceAction::VISIT;
  };
  NanoCDR_Deserializer deserializer;
  const auto result = Walk(parser, Bytes(serializer), deserializer, options);
  EXPECT_EQ(result.events, (std::vector<std::string>{"t/b[0] = blob:xyz", "t/tail = UINT32:42", "finish"}));
  EXPECT_TRUE(result.complete);
  EXPECT_EQ(result.bytes_left, 0u);
}

TEST(SkipElements, MessageCutAtAnyLength) {
  Parser parser("t", ROSType("p/M"), kMarker);
  const auto whole = Marker(12, 9);
  uint64_t skipped = 0;
  for (size_t size = 0; size < whole.size(); size++) {
    // A copy of its own, so that AddressSanitizer sees a read past the cut.
    const std::vector<uint8_t> cut(whole.begin(), whole.begin() + size);
    NanoCDR_Deserializer deserializer;
    EXPECT_TRUE(Walk(parser, cut, deserializer, CountOnly(&skipped)).refused) << size << " bytes";
  }
  EXPECT_GT(skipped, 0u);  // the cuts after the points

  // Few elements, so that the padding before the first one is cut as well (at 9 to 11 bytes).
  const auto few = Marker(1, 1);
  const size_t points_end = 4 + 4 + 4 + 24;  // header, count, padding, one point
  for (size_t size = 0; size < points_end; size++) {
    const std::vector<uint8_t> cut(few.begin(), few.begin() + size);
    skipped = 0;
    NanoCDR_Deserializer deserializer;
    EXPECT_TRUE(Walk(parser, cut, deserializer, CountOnly(&skipped)).refused) << size << " bytes";
    EXPECT_EQ(skipped, 0u) << size << " bytes";
  }
}

// 1 to 3 bytes of padding before values narrower than 8 bytes, and an array that starts aligned.
TEST(SkipElements, NarrowValuesAndTheirPadding) {
  struct Case {
    BuiltinType type;
    size_t lead;
    size_t padding;
  };
  for (const auto& [type, lead, padding] : {Case{FLOAT32, 1, 3}, {FLOAT32, 2, 2}, {FLOAT32, 3, 1}, {UINT16, 1, 1}}) {
    const std::string name = type == FLOAT32 ? "float32" : "uint16";
    const std::string what = name + " after " + std::to_string(lead);
    Parser parser(
        "t", ROSType("p/M"),
        "uint8[" + std::to_string(lead) + "] a\n" + name + "[200] d\nuint16[200] e\nuint8 b\nuint32 c\n");
    NanoCDR_Serializer serializer;
    for (size_t i = 0; i < lead; i++) {
      serializer.serialize(UINT8, Variant(uint8_t(i)));
    }
    for (int i = 0; i < 200; i++) {
      type == FLOAT32 ? serializer.serialize(FLOAT32, Variant(float(i)))
                      : serializer.serialize(UINT16, Variant(uint16_t(i)));
    }
    for (int i = 0; i < 200; i++) {
      serializer.serialize(UINT16, Variant(uint16_t(i)));
    }
    serializer.serialize(UINT8, Variant(uint8_t(77)));
    serializer.serializeUInt32(42);
    const auto whole = Bytes(serializer);

    ExpectSameAsOneByOne(parser, whole, {}, 400, what);
    NanoCDR_Deserializer deserializer;
    const auto result = Walk(parser, whole, deserializer);
    ASSERT_EQ(result.events.size(), lead + 3) << what;
    EXPECT_EQ(result.events[lead], "t/b = UINT8:77") << what;
    EXPECT_EQ(result.events[lead + 1], "t/c = UINT32:42") << what;
    EXPECT_EQ(result.bytes_left, 0u) << what;

    const size_t first = 4 + lead + padding;  // of the first array
    const size_t first_end = first + 200 * static_cast<size_t>(builtinSize(type));
    const size_t second_end = first_end + 400;
    for (size_t size = 0; size < whole.size(); size++) {
      uint64_t skipped = 0;
      WalkOptions options;
      options.skipped_elements = &skipped;
      const std::vector<uint8_t> cut(whole.begin(), whole.begin() + size);
      EXPECT_TRUE(Walk(parser, cut, deserializer, options).refused) << what << ", " << size << " bytes";
      EXPECT_EQ(skipped, size < first_end ? 0u : size < second_end ? 200u : 400u) << what << ", " << size << " bytes";
    }
  }
}

// Only plain CDR gets as far as the walk: the other encapsulations are refused by init().
TEST(SkipElements, OtherEncapsulationsAreRefused) {
  Parser parser("t", ROSType("p/M"), "float64[] data\nuint32 tail\n");
  for (const uint8_t encapsulation : {2, 3, 6, 7, 8, 9, 10, 11}) {
    auto buffer = Doubles(false, 150);
    buffer[1] = encapsulation;
    NanoCDR_Deserializer deserializer;
    EXPECT_THROW(deserializer.init(buffer), std::runtime_error) << int(encapsulation);
    const auto result = Walk(parser, buffer, deserializer, CountOnly(nullptr));
    EXPECT_TRUE(result.refused) << int(encapsulation);
    EXPECT_TRUE(result.events.empty()) << int(encapsulation);
  }
}

TEST(SkipElements, HostileCounts) {
  Parser points("t", ROSType("p/M"), "geometry_msgs/Point[] points\nuint32 tail\n" + kPoint);
  for (const uint32_t count : {3u, 20u, 52u, 53u, 0x7fffffffu, 0x80000000u, 0xffffffffu}) {
    NanoCDR_Serializer serializer;
    serializer.serializeUInt32(count);
    for (int i = 0; i < 6; i++) {
      serializer.serialize(FLOAT64, Variant(double(i)));
    }
    ExpectSameAsOneByOne(points, Bytes(serializer), CountOnly(nullptr), 0, std::to_string(count));
    NanoCDR_Deserializer deserializer;
    EXPECT_TRUE(Walk(points, Bytes(serializer), deserializer, CountOnly(nullptr)).refused) << count;
  }

  // Sizes that do not fit in 32 or 64 bits: 2^31-1 values in a value, 4 levels deep.
  std::string definition = "p/A[] v\nuint32 tail\n";
  for (const auto& [name, type] : {std::pair{"A", "p/B"}, {"B", "p/C"}, {"C", "p/D"}, {"D", "float64"}}) {
    definition += kSeparator + "MSG: p/" + name + "\n" + type + "[2147483647] x\n";
  }
  Parser huge("t", ROSType("p/M"), definition);
  NanoCDR_Serializer serializer;
  serializer.serializeUInt32(8);
  serializer.serialize(FLOAT64, Variant(1.0));
  ExpectSameAsOneByOne(huge, Bytes(serializer), CountOnly(nullptr), 0);
}

TEST(SkipElements, BigEndian) {
  nanocdr::Encoder encoder(nanocdr::CdrHeader{nanocdr::Endianness::CDR_BIG_ENDIAN});
  encoder.encode(uint32_t(150));
  for (int i = 0; i < 150; i++) {
    encoder.encode(double(i));
  }
  encoder.encode(uint32_t(42));
  const auto encoded = encoder.encodedBuffer();
  const std::vector<uint8_t> buffer(encoded.begin(), encoded.end());

  Parser parser("t", ROSType("p/M"), "float64[] data\nuint32 tail\n");
  ExpectSameAsOneByOne(parser, buffer, {}, 150);
  NanoCDR_Deserializer deserializer;
  EXPECT_EQ(Walk(parser, buffer, deserializer).events.front(), "t/tail = UINT32:42");
}

TEST(SkipElements, Ros1HasNoPadding) {
  // The doubles start 4 bytes after a multiple of 8.
  Parser parser("t", ROSType("p/M"), "float64[] data\ngeometry_msgs/Point[] points\nuint32 tail\n" + kPoint);
  std::vector<uint8_t> buffer(4 + 150 * 8 + 4 + 2 * 24 + 4, 0);
  buffer[0] = 150;
  buffer[4 + 150 * 8] = 2;
  buffer[4 + 150 * 8 + 4 + 2 * 24] = 42;

  uint64_t skipped = 0;
  ROS_Deserializer deserializer;
  const auto result = Walk(parser, buffer, deserializer, CountOnly(&skipped));
  EXPECT_EQ(skipped, 152u);
  EXPECT_EQ(result.bytes_left, 0u);
  EXPECT_EQ(result.events, (std::vector<std::string>{"t/tail = UINT32:42", "finish"}));
}

TEST(SkipElements, Ros1CutMessage) {
  Parser parser("t", ROSType("p/M"), "uint32 lead\nfloat64[] data\nuint32 tail\n");
  std::vector<uint8_t> buffer(4 + 4 + 150 * 8 + 4, 0);
  buffer[4] = 150;
  ROS_Deserializer deserializer;
  for (size_t size = 0; size <= buffer.size(); size++) {
    const std::vector<uint8_t> cut(buffer.begin(), buffer.begin() + size);
    uint64_t skipped = 0;
    WalkOptions options;
    options.skipped_elements = &skipped;
    EXPECT_EQ(Walk(parser, cut, deserializer, options).refused, size < buffer.size()) << size << " bytes";
    EXPECT_EQ(skipped, size < 4 + 4 + 150 * 8 ? 0u : 150u) << size << " bytes";
  }
}

TEST(SkipElements, SameOutputOfTheLibraryWriters) {
  Parser parser("t", ROSType("p/M"), "float64[] data\nuint32 tail\n");
  const auto buffer = Doubles(false, 150);
  for (const auto policy : {Parser::DISCARD_LARGE_ARRAYS, Parser::KEEP_LARGE_ARRAYS}) {
    parser.setMaxArrayPolicy(policy, 100);
    NanoCDR_Deserializer deserializer;
    OneByOneDeserializer one_by_one;
    FlatMessage flat, expected_flat;
    EXPECT_EQ(
        parser.deserialize(buffer, &flat, &deserializer), parser.deserialize(buffer, &expected_flat, &one_by_one));
    ASSERT_EQ(flat.value.size(), policy == Parser::KEEP_LARGE_ARRAYS ? 101u : 1u);
    ASSERT_EQ(flat.value.size(), expected_flat.value.size());
    for (size_t i = 0; i < flat.value.size(); i++) {
      EXPECT_EQ(flat.value[i].first.toStdString(), expected_flat.value[i].first.toStdString());
      EXPECT_EQ(flat.value[i].second.convert<double>(), expected_flat.value[i].second.convert<double>());
    }

    std::vector<uint8_t> msgpack, expected_msgpack;
    MsgpackMessageWriter writer(&msgpack), expected_writer(&expected_msgpack);
    parser.walkSchema(buffer, &deserializer, &writer);
    parser.walkSchema(buffer, &one_by_one, &expected_writer);
    EXPECT_EQ(msgpack, expected_msgpack);
  }
}
