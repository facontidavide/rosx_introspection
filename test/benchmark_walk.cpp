/// Compares the shortcuts of Parser::walkSchema() with reading every value one by one, on generated messages.
/// Usage: ./walk_benchmark [rounds]
/// Each figure is the best of the rounds; the variants of a case take turns in every round.

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <limits>
#include <string>
#include <vector>

#include "rosx_introspection/flat_message_writer.hpp"
#include "rosx_introspection/msgpack_message_writer.hpp"
#include "rosx_introspection/ros_parser.hpp"
#include "rosx_introspection/serializer.hpp"

using namespace RosMsgParser;

using Messages = std::vector<std::vector<uint8_t>>;

/// Not one of the classes that the parser knows, so it takes no shortcut.
class OneByOneDeserializer : public NanoCDR_Deserializer {};

static const std::string kSeparator =
    "================================================================================\n";
static const std::string kPoint = kSeparator + "MSG: geometry_msgs/Point\nfloat64 x\nfloat64 y\nfloat64 z\n";
static const std::string kColor = kSeparator + "MSG: std_msgs/ColorRGBA\nfloat32 r\nfloat32 g\nfloat32 b\nfloat32 a\n";

static std::vector<uint8_t> bytes(const Serializer& serializer) {
  return {serializer.getBufferData(), serializer.getBufferData() + serializer.getBufferSize()};
}

static double nanosecondsPerMessage(const Messages& messages, const std::function<void(Span<const uint8_t>)>& decode) {
  using Clock = std::chrono::steady_clock;
  const auto start = Clock::now();
  size_t count = 0;
  double elapsed = 0;
  do {
    for (const auto& message : messages) {
      decode(message);
    }
    count += messages.size();
    elapsed = std::chrono::duration<double, std::nano>(Clock::now() - start).count();
  } while (elapsed < 2e7);
  return elapsed / static_cast<double>(count);
}

struct Variation {
  const char* name;
  Deserializer* deserializer;
  WalkOptions options;
};

static void compare(
    const std::string& name, const Parser& parser, const Messages& messages, const std::vector<Variation>& variations,
    int rounds) {
  for (const bool flat : {true, false}) {
    std::vector<double> best(variations.size(), std::numeric_limits<double>::max());
    FlatMessage flat_message;
    flat_message.schema = parser.getSchema();
    std::vector<uint8_t> msgpack;
    for (int round = 0; round < rounds; round++) {
      for (size_t i = 0; i < variations.size(); i++) {
        const auto& variation = variations[i];
        const auto decode = [&](Span<const uint8_t> message) {
          if (flat) {
            FlatMessageWriter writer(&flat_message, Parser::STORE_BLOB_AS_REFERENCE);
            parser.walkSchema(message, variation.deserializer, &writer, variation.options);
          } else {
            MsgpackMessageWriter writer(&msgpack);
            parser.walkSchema(message, variation.deserializer, &writer, variation.options);
          }
        };
        best[i] = std::min(best[i], nanosecondsPerMessage(messages, decode));
      }
    }
    for (size_t i = 0; i < variations.size(); i++) {
      printf(
          "%-34s %-8s %-12s %12.0f ns/msg %8.2fx\n", name.c_str(), flat ? "flat" : "msgpack", variations[i].name,
          best[i], best[0] / best[i]);
    }
  }
}

static void skippedElements(int rounds) {
  NanoCDR_Deserializer known;
  OneByOneDeserializer one_by_one;
  WalkOptions count_only;
  count_only.on_sequence = [](const FieldLeaf&, uint32_t) { return SequenceAction::COUNT_ONLY; };

  for (const int count : {200, 10000}) {
    Parser parser("t", ROSType("p/M"), "float64[] data\nuint32 tail\n");
    NanoCDR_Serializer serializer;
    serializer.serializeUInt32(count);
    for (int i = 0; i < count; i++) {
      serializer.serialize(FLOAT64, Variant(double(i)));
    }
    serializer.serializeUInt32(42);
    compare(
        "discarded float64[" + std::to_string(count) + "]", parser, {bytes(serializer)},
        {{"one by one", &one_by_one, {}}, {"skip", &known, {}}}, rounds);
  }
  for (const int count : {1, 10, 1000, 10000}) {
    Parser parser(
        "t", ROSType("p/M"),
        "geometry_msgs/Point[] points\nstd_msgs/ColorRGBA[] colors\nuint32 tail\n" + kPoint + kColor);
    NanoCDR_Serializer serializer;
    serializer.serializeUInt32(count);
    for (int i = 0; i < 3 * count; i++) {
      serializer.serialize(FLOAT64, Variant(double(i)));
    }
    serializer.serializeUInt32(count);
    for (int i = 0; i < 4 * count; i++) {
      serializer.serialize(FLOAT32, Variant(float(i)));
    }
    serializer.serializeUInt32(42);
    compare(
        "count only, " + std::to_string(count) + " points, colors", parser, {bytes(serializer)},
        {{"one by one", &one_by_one, count_only}, {"skip", &known, count_only}}, rounds);
  }
}

int main(int argc, char* argv[]) {
  const int rounds = (argc >= 2) ? std::atoi(argv[1]) : 5;
  skippedElements(rounds);
  return 0;
}
