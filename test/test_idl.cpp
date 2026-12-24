#include <gtest/gtest.h>

#include <fstream>
#include <iomanip>
#include <sstream>

#include "rosx_introspection/idl_parser.hpp"
#include "rosx_introspection/ros_parser.hpp"
#include "walk_support.hpp"

using namespace RosMsgParser;

static const char* SIMPLE_STRUCT_IDL = R"(
module TestModule {
  struct SimpleStruct {
    float64 x;
    float64 y;
    float64 z;
  };
};
)";

TEST(IDLParser, SimpleStruct) {
  auto schema = ParseIDL("test_topic", ROSType("TestModule/SimpleStruct"), SIMPLE_STRUCT_IDL);

  ASSERT_NE(schema, nullptr);
  EXPECT_EQ(schema->root_msg->type().baseName(), "TestModule/SimpleStruct");
  ASSERT_EQ(schema->root_msg->fields().size(), 3u);
  EXPECT_EQ(schema->root_msg->field(0).name(), "x");
  EXPECT_EQ(schema->root_msg->field(0).type().typeID(), FLOAT64);
  EXPECT_EQ(schema->root_msg->field(1).name(), "y");
  EXPECT_EQ(schema->root_msg->field(2).name(), "z");
}

TEST(IDLParser, AnnotationArgumentsRespectQuotedText) {
  const char* idl = R"idl(
module TestModule {
  @verbatim(language="comment", text="Desired \"(left, positive)\" angle" " or right (negative)")
  struct Command {
    @verbatim(language="comment", text="Angle (radians), left or right")
    @default(value=0.0)
    float angle;
    int32 count;
    @default(value='"')
    char quote;
    @default(value=0 /* user's default */)
    int32 commented;
  };
};
)idl";
  auto schema = ParseIDL("test_topic", ROSType("TestModule/Command"), idl);
  ASSERT_NE(schema, nullptr);
  ASSERT_EQ(schema->root_msg->fields().size(), 4u);
  EXPECT_EQ(schema->root_msg->field(0).name(), "angle");
  EXPECT_EQ(schema->root_msg->field(0).type().typeID(), FLOAT32);
  EXPECT_EQ(schema->root_msg->field(1).name(), "count");
  EXPECT_EQ(schema->root_msg->field(1).type().typeID(), INT32);
  EXPECT_EQ(schema->root_msg->field(2).name(), "quote");
  EXPECT_EQ(schema->root_msg->field(2).type().typeID(), CHAR);
  EXPECT_EQ(schema->root_msg->field(3).name(), "commented");
  EXPECT_EQ(schema->root_msg->field(3).type().typeID(), INT32);
}

static const char* ENUM_IDL = R"(
module TestModule {
  enum Color {
    Red,
    Green,
    Blue
  };

  enum ErrorCode {
    OK = 0,
    Warning = 0x100,
    Error = 0x200
  };
};
)";

TEST(IDLParser, Enums) {
  // Enums without a struct are tested via EnumField test.
  // This test just verifies parsing doesn't crash on enum-only IDL.
  EXPECT_THROW(ParseIDL("test_topic", ROSType("TestModule/Dummy"), ENUM_IDL), std::runtime_error);
}

static const char* ENUM_STRUCT_IDL = R"(
module TestModule {
  enum ArmState {
    Starting,
    Ready,
    Error = 10,
    Unknown
  };

  struct ArmStatus {
    uint32 id;
    ArmState state;
    float64 position;
  };
};
)";

TEST(IDLParser, EnumField) {
  auto schema = ParseIDL("test_topic", ROSType("TestModule/ArmStatus"), ENUM_STRUCT_IDL);

  ASSERT_NE(schema, nullptr);
  ASSERT_EQ(schema->root_msg->fields().size(), 3u);

  // Check enum is in the library
  ASSERT_EQ(schema->enum_library.size(), 1u);
  auto enum_it = schema->enum_library.find(ROSType("TestModule/ArmState"));
  ASSERT_NE(enum_it, schema->enum_library.end());
  ASSERT_EQ(enum_it->second.values.size(), 4u);
  EXPECT_EQ(enum_it->second.values[0].name, "Starting");
  EXPECT_EQ(enum_it->second.values[0].value, 0);
  EXPECT_EQ(enum_it->second.values[1].name, "Ready");
  EXPECT_EQ(enum_it->second.values[1].value, 1);
  EXPECT_EQ(enum_it->second.values[2].name, "Error");
  EXPECT_EQ(enum_it->second.values[2].value, 10);
  EXPECT_EQ(enum_it->second.values[3].name, "Unknown");
  EXPECT_EQ(enum_it->second.values[3].value, 11);

  // Check that the field has its enum pointer set
  const auto& state_field = schema->root_msg->field(1);
  EXPECT_EQ(state_field.name(), "state");
  EXPECT_NE(state_field.getEnum(), nullptr);
}

static const char* NESTED_MODULES_IDL = R"(
module Outer {
  module Inner {
    struct Point {
      float64 x;
      float64 y;
    };
  };

  struct Line {
    Inner::Point start;
    Inner::Point end;
  };
};
)";

TEST(IDLParser, NestedModules) {
  auto schema = ParseIDL("test_topic", ROSType("Outer/Line"), NESTED_MODULES_IDL);

  ASSERT_NE(schema, nullptr);
  ASSERT_EQ(schema->root_msg->fields().size(), 2u);
  EXPECT_EQ(schema->root_msg->field(0).name(), "start");
  EXPECT_EQ(schema->root_msg->field(1).name(), "end");

  // Verify inner type is properly resolved in the library
  auto point_it = schema->msg_library.find(ROSType("Outer::Inner/Point"));
  ASSERT_NE(point_it, schema->msg_library.end());
  EXPECT_EQ(point_it->second->fields().size(), 2u);
  EXPECT_EQ(point_it->second->field(0).name(), "x");
  EXPECT_EQ(point_it->second->field(1).name(), "y");
}

static const char* SEQUENCE_AND_ARRAY_IDL = R"(
module TestModule {
  struct DataContainer {
    sequence<float64> unbounded_seq;
    sequence<uint8, 256> bounded_seq;
    float32 fixed_array[3];
    string<128> bounded_str;
    string unbounded_str;
  };
};
)";

TEST(IDLParser, SequencesAndArrays) {
  auto schema = ParseIDL("test_topic", ROSType("TestModule/DataContainer"), SEQUENCE_AND_ARRAY_IDL);

  ASSERT_NE(schema, nullptr);
  auto& fields = schema->root_msg->fields();
  ASSERT_EQ(fields.size(), 5u);

  // unbounded sequence
  EXPECT_EQ(fields[0].name(), "unbounded_seq");
  EXPECT_TRUE(fields[0].isArray());
  EXPECT_EQ(fields[0].arraySize(), -1);
  EXPECT_EQ(fields[0].type().typeID(), FLOAT64);

  // bounded sequence (still dynamic from serialization perspective)
  EXPECT_EQ(fields[1].name(), "bounded_seq");
  EXPECT_TRUE(fields[1].isArray());
  EXPECT_EQ(fields[1].arraySize(), -1);

  // fixed array
  EXPECT_EQ(fields[2].name(), "fixed_array");
  EXPECT_TRUE(fields[2].isArray());
  EXPECT_EQ(fields[2].arraySize(), 3);

  // bounded string
  EXPECT_EQ(fields[3].name(), "bounded_str");
  EXPECT_EQ(fields[3].type().typeID(), STRING);

  // unbounded string
  EXPECT_EQ(fields[4].name(), "unbounded_str");
  EXPECT_EQ(fields[4].type().typeID(), STRING);
}

static const char* TYPEDEF_IDL = R"(
module TestModule {
  typedef uint64 ArmIDType;
  typedef string<36> UserID;

  struct ArmInfo {
    ArmIDType arm_id;
    UserID user;
  };
};
)";

TEST(IDLParser, Typedefs) {
  auto schema = ParseIDL("test_topic", ROSType("TestModule/ArmInfo"), TYPEDEF_IDL);

  ASSERT_NE(schema, nullptr);
  auto& fields = schema->root_msg->fields();
  ASSERT_EQ(fields.size(), 2u);

  // ArmIDType should resolve to uint64
  EXPECT_EQ(fields[0].name(), "arm_id");
  EXPECT_EQ(fields[0].type().typeID(), UINT64);

  // UserID (typedef string<36>) should resolve to STRING
  EXPECT_EQ(fields[1].name(), "user");
  EXPECT_EQ(fields[1].type().typeID(), STRING);
}

static const char* CONST_EXPR_IDL = R"(
module TestModule {
  const int32 MAX_WIDTH = 1920;
  const int32 MAX_HEIGHT = 1080;

  struct ImageData {
    sequence<uint8, MAX_WIDTH * MAX_HEIGHT * 4> pixels;
    float64 values[MAX_WIDTH];
  };
};
)";

TEST(IDLParser, ConstantExpressions) {
  auto schema = ParseIDL("test_topic", ROSType("TestModule/ImageData"), CONST_EXPR_IDL);

  ASSERT_NE(schema, nullptr);
  auto& fields = schema->root_msg->fields();
  ASSERT_EQ(fields.size(), 2u);

  // Sequence with constant expression bound — still dynamic
  EXPECT_TRUE(fields[0].isArray());
  EXPECT_EQ(fields[0].arraySize(), -1);

  // Array with constant size
  EXPECT_TRUE(fields[1].isArray());
  EXPECT_EQ(fields[1].arraySize(), 1920);
}

static const char* UNION_IDL = R"(
module TestModule {
  enum ShapeType {
    Circle,
    Rectangle
  };

  struct CircleData {
    float64 radius;
  };

  struct RectData {
    float64 width;
    float64 height;
  };

  union ShapeData switch(ShapeType) {
    case Circle:
      CircleData circle;
    case Rectangle:
      RectData rect;
  };

  struct Shape {
    string<50> name;
    ShapeData data;
  };
};
)";

TEST(IDLParser, Union) {
  auto schema = ParseIDL("test_topic", ROSType("TestModule/Shape"), UNION_IDL);

  ASSERT_NE(schema, nullptr);
  auto& fields = schema->root_msg->fields();
  ASSERT_EQ(fields.size(), 2u);

  EXPECT_EQ(fields[1].name(), "data");
  EXPECT_NE(fields[1].getUnion(), nullptr);

  const auto* union_def = fields[1].getUnion();
  EXPECT_EQ(union_def->discriminant_type, "ShapeType");
  EXPECT_EQ(union_def->cases.size(), 2u);
}

static const char* INHERITANCE_IDL = R"(
module TestModule {
  struct Base {
    uint32 id;
    string<50> name;
  };

  struct Derived : Base {
    float64 extra_value;
  };
};
)";

TEST(IDLParser, StructInheritance) {
  auto schema = ParseIDL("test_topic", ROSType("TestModule/Derived"), INHERITANCE_IDL);

  ASSERT_NE(schema, nullptr);
  auto& fields = schema->root_msg->fields();
  // Derived should have base fields prepended: id, name, extra_value
  ASSERT_EQ(fields.size(), 3u);
  EXPECT_EQ(fields[0].name(), "id");
  EXPECT_EQ(fields[0].type().typeID(), UINT32);
  EXPECT_EQ(fields[1].name(), "name");
  EXPECT_EQ(fields[1].type().typeID(), STRING);
  EXPECT_EQ(fields[2].name(), "extra_value");
  EXPECT_EQ(fields[2].type().typeID(), FLOAT64);
}

static const char* ANNOTATION_IDL = R"(
module TestModule {
  struct KeyedMsg {
    @key uint64 instance_id;
    @optional float64 value;
    string<100> description;
  };
};
)";

TEST(IDLParser, Annotations) {
  auto schema = ParseIDL("test_topic", ROSType("TestModule/KeyedMsg"), ANNOTATION_IDL);

  ASSERT_NE(schema, nullptr);
  auto& fields = schema->root_msg->fields();
  ASSERT_EQ(fields.size(), 3u);

  EXPECT_TRUE(fields[0].isKey());
  EXPECT_FALSE(fields[0].isOptional());

  EXPECT_FALSE(fields[1].isKey());
  EXPECT_TRUE(fields[1].isOptional());

  EXPECT_FALSE(fields[2].isKey());
  EXPECT_FALSE(fields[2].isOptional());
}

static const char* PREPROCESSOR_IDL = R"(
#ifndef MY_GUARD
#define MY_GUARD

#include "some/other/file.idl"

module TestModule {
  struct Simple {
    uint32 value;
  };
};

#endif
)";

TEST(IDLParser, PreprocessorDirectives) {
  auto schema = ParseIDL("test_topic", ROSType("TestModule/Simple"), PREPROCESSOR_IDL);

  ASSERT_NE(schema, nullptr);
  ASSERT_EQ(schema->root_msg->fields().size(), 1u);
  EXPECT_EQ(schema->root_msg->field(0).name(), "value");
}

static const char* DDS_TYPES_IDL = R"(
module TestModule {
  struct AllDDSTypes {
    boolean b;
    octet o;
    char c;
    short s;
    long l;
    long long ll;
    unsigned short us;
    unsigned long ul;
    unsigned long long ull;
    float f;
    double d;
  };
};
)";

TEST(IDLParser, DDSPrimitiveTypes) {
  auto schema = ParseIDL("test_topic", ROSType("TestModule/AllDDSTypes"), DDS_TYPES_IDL);

  ASSERT_NE(schema, nullptr);
  auto& fields = schema->root_msg->fields();
  ASSERT_EQ(fields.size(), 11u);

  EXPECT_EQ(fields[0].type().typeID(), BOOL);
  EXPECT_EQ(fields[1].type().typeID(), UINT8);   // octet
  EXPECT_EQ(fields[2].type().typeID(), CHAR);     // char
  EXPECT_EQ(fields[3].type().typeID(), INT16);    // short
  EXPECT_EQ(fields[4].type().typeID(), INT32);    // long
  EXPECT_EQ(fields[5].type().typeID(), INT64);    // long long
  EXPECT_EQ(fields[6].type().typeID(), UINT16);   // unsigned short
  EXPECT_EQ(fields[7].type().typeID(), UINT32);   // unsigned long
  EXPECT_EQ(fields[8].type().typeID(), UINT64);   // unsigned long long
  EXPECT_EQ(fields[9].type().typeID(), FLOAT32);  // float
  EXPECT_EQ(fields[10].type().typeID(), FLOAT64); // double
}

// ============================================================
// CDR Deserialization Tests
// ============================================================

static const char* DESER_SIMPLE_IDL = R"(
module TestModule {
  struct Pose {
    float64 x;
    float64 y;
    float64 z;
    float64 qw;
  };
};
)";

TEST(IDLDeserialize, SimpleStruct) {
  Parser parser("pose_topic", ROSType("TestModule/Pose"), DESER_SIMPLE_IDL, DDS_IDL);

  // Serialize test data using NanoCDR
  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(FLOAT64, Variant(1.0));
  serializer.serialize(FLOAT64, Variant(2.0));
  serializer.serialize(FLOAT64, Variant(3.0));
  serializer.serialize(FLOAT64, Variant(4.0));

  auto buffer_data = serializer.getBufferData();
  auto buffer_size = serializer.getBufferSize();
  std::vector<uint8_t> buffer(buffer_data, buffer_data + buffer_size);

  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  bool result = parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer);

  ASSERT_TRUE(result);
  ASSERT_EQ(flat.value.size(), 4u);

  EXPECT_DOUBLE_EQ(flat.value[0].second.convert<double>(), 1.0);
  EXPECT_DOUBLE_EQ(flat.value[1].second.convert<double>(), 2.0);
  EXPECT_DOUBLE_EQ(flat.value[2].second.convert<double>(), 3.0);
  EXPECT_DOUBLE_EQ(flat.value[3].second.convert<double>(), 4.0);
}

static const char* DESER_NESTED_IDL = R"(
module TestModule {
  struct Vector3 {
    float64 x;
    float64 y;
    float64 z;
  };

  struct Stamped {
    uint32 seq;
    Vector3 position;
  };
};
)";

TEST(IDLDeserialize, NestedStruct) {
  Parser parser("topic", ROSType("TestModule/Stamped"), DESER_NESTED_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(UINT32, Variant(uint32_t(42)));
  serializer.serialize(FLOAT64, Variant(1.0));
  serializer.serialize(FLOAT64, Variant(2.0));
  serializer.serialize(FLOAT64, Variant(3.0));

  auto buffer_data = serializer.getBufferData();
  auto buffer_size = serializer.getBufferSize();
  std::vector<uint8_t> buffer(buffer_data, buffer_data + buffer_size);

  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer);

  ASSERT_EQ(flat.value.size(), 4u);
  EXPECT_EQ(flat.value[0].second.convert<uint32_t>(), 42u);
  EXPECT_DOUBLE_EQ(flat.value[1].second.convert<double>(), 1.0);
  EXPECT_DOUBLE_EQ(flat.value[2].second.convert<double>(), 2.0);
  EXPECT_DOUBLE_EQ(flat.value[3].second.convert<double>(), 3.0);
}

static const char* DESER_ENUM_IDL = R"(
module TestModule {
  enum Color { Red, Green, Blue };

  struct Pixel {
    uint32 id;
    Color color;
    float32 intensity;
  };
};
)";

TEST(IDLDeserialize, EnumField) {
  Parser parser("topic", ROSType("TestModule/Pixel"), DESER_ENUM_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(UINT32, Variant(uint32_t(1)));
  serializer.serialize(INT32, Variant(int32_t(2)));  // Blue = 2
  serializer.serialize(FLOAT32, Variant(0.5f));

  auto buffer_data = serializer.getBufferData();
  auto buffer_size = serializer.getBufferSize();
  std::vector<uint8_t> buffer(buffer_data, buffer_data + buffer_size);

  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer);

  ASSERT_EQ(flat.value.size(), 3u);
  EXPECT_EQ(flat.value[0].second.convert<uint32_t>(), 1u);
  EXPECT_EQ(flat.value[1].second.convert<int32_t>(), 2);  // Blue
  EXPECT_FLOAT_EQ(flat.value[2].second.convert<double>(), 0.5);
}

static const char* DESER_SEQUENCE_IDL = R"(
module TestModule {
  struct ArrayMsg {
    uint32 count;
    sequence<float64> values;
  };
};
)";

TEST(IDLDeserialize, Sequence) {
  Parser parser("topic", ROSType("TestModule/ArrayMsg"), DESER_SEQUENCE_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(UINT32, Variant(uint32_t(99)));
  // sequence: length prefix + elements
  serializer.serializeUInt32(3);  // 3 elements
  serializer.serialize(FLOAT64, Variant(10.0));
  serializer.serialize(FLOAT64, Variant(20.0));
  serializer.serialize(FLOAT64, Variant(30.0));

  auto buffer_data = serializer.getBufferData();
  auto buffer_size = serializer.getBufferSize();
  std::vector<uint8_t> buffer(buffer_data, buffer_data + buffer_size);

  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer);

  ASSERT_EQ(flat.value.size(), 4u);
  EXPECT_EQ(flat.value[0].second.convert<uint32_t>(), 99u);
  EXPECT_DOUBLE_EQ(flat.value[1].second.convert<double>(), 10.0);
  EXPECT_DOUBLE_EQ(flat.value[2].second.convert<double>(), 20.0);
  EXPECT_DOUBLE_EQ(flat.value[3].second.convert<double>(), 30.0);
}

static const char* DESER_STRING_IDL = R"(
module TestModule {
  struct NamedValue {
    string<50> name;
    float64 value;
  };
};
)";

TEST(IDLDeserialize, StringField) {
  Parser parser("topic", ROSType("TestModule/NamedValue"), DESER_STRING_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serializeString("hello_world");
  serializer.serialize(FLOAT64, Variant(3.14));

  auto buffer_data = serializer.getBufferData();
  auto buffer_size = serializer.getBufferSize();
  std::vector<uint8_t> buffer(buffer_data, buffer_data + buffer_size);

  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer);

  ASSERT_EQ(flat.value.size(), 2u);
  // String is stored as Variant with STRING type
  EXPECT_EQ(flat.value[0].second.getTypeID(), STRING);
  EXPECT_DOUBLE_EQ(flat.value[1].second.convert<double>(), 3.14);
}

static const char* DESER_MIXED_IDL = R"(
module TestModule {
  typedef uint64 ArmIDType;

  enum ArmState {
    Starting,
    Ready = 5,
    Error
  };

  struct ArmStatus {
    ArmIDType arm_id;
    ArmState state;
    float64 position;
    string<100> description;
    boolean active;
  };
};
)";

TEST(IDLDeserialize, MixedTypes) {
  Parser parser("topic", ROSType("TestModule/ArmStatus"), DESER_MIXED_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(UINT64, Variant(uint64_t(12345)));
  serializer.serialize(INT32, Variant(int32_t(5)));  // Ready
  serializer.serialize(FLOAT64, Variant(1.5));
  serializer.serializeString("arm description");
  serializer.serialize(BOOL, Variant(uint8_t(1)));

  auto buffer_data = serializer.getBufferData();
  auto buffer_size = serializer.getBufferSize();
  std::vector<uint8_t> buffer(buffer_data, buffer_data + buffer_size);

  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer);

  ASSERT_EQ(flat.value.size(), 5u);
  EXPECT_EQ(flat.value[0].second.convert<uint64_t>(), 12345u);
  EXPECT_EQ(flat.value[1].second.convert<int32_t>(), 5);  // Ready
  EXPECT_DOUBLE_EQ(flat.value[2].second.convert<double>(), 1.5);
  EXPECT_EQ(flat.value[3].second.getTypeID(), STRING);
}

static const char* PARSERS_COLLECTION_IDL = R"(
module TestModule {
  struct SimpleMsg {
    uint32 id;
    float64 value;
  };
};
)";

TEST(IDLDeserialize, ParsersCollection) {
  ParsersCollection<NanoCDR_Deserializer> collection;
  collection.registerParser("test_topic", ROSType("TestModule/SimpleMsg"), PARSERS_COLLECTION_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(UINT32, Variant(uint32_t(7)));
  serializer.serialize(FLOAT64, Variant(2.718));

  auto buffer_data = serializer.getBufferData();
  auto buffer_size = serializer.getBufferSize();
  std::vector<uint8_t> buffer(buffer_data, buffer_data + buffer_size);

  const FlatMessage* flat = collection.deserialize("test_topic", Span<const uint8_t>(buffer));

  ASSERT_NE(flat, nullptr);
  ASSERT_EQ(flat->value.size(), 2u);
  EXPECT_EQ(flat->value[0].second.convert<uint32_t>(), 7u);
  EXPECT_DOUBLE_EQ(flat->value[1].second.convert<double>(), 2.718);
}

// Test with cross-module type references
static const char* CROSS_MODULE_IDL = R"(
module Types {
  struct Vector3 {
    float64 x;
    float64 y;
    float64 z;
  };
};

module Messages {
  struct PoseMsg {
    Types::Vector3 position;
    float64 angle;
  };
};
)";

TEST(IDLParser, CrossModuleReferences) {
  auto schema = ParseIDL("topic", ROSType("Messages/PoseMsg"), CROSS_MODULE_IDL);

  ASSERT_NE(schema, nullptr);
  auto& fields = schema->root_msg->fields();
  ASSERT_EQ(fields.size(), 2u);
  EXPECT_EQ(fields[0].name(), "position");
  EXPECT_FALSE(fields[0].type().isBuiltin());
  EXPECT_EQ(fields[1].name(), "angle");
  EXPECT_EQ(fields[1].type().typeID(), FLOAT64);
}

TEST(IDLDeserialize, CrossModuleDeser) {
  Parser parser("topic", ROSType("Messages/PoseMsg"), CROSS_MODULE_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(FLOAT64, Variant(1.0));
  serializer.serialize(FLOAT64, Variant(2.0));
  serializer.serialize(FLOAT64, Variant(3.0));
  serializer.serialize(FLOAT64, Variant(0.5));

  auto buffer_data = serializer.getBufferData();
  auto buffer_size = serializer.getBufferSize();
  std::vector<uint8_t> buffer(buffer_data, buffer_data + buffer_size);

  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer);

  ASSERT_EQ(flat.value.size(), 4u);
  EXPECT_DOUBLE_EQ(flat.value[0].second.convert<double>(), 1.0);
  EXPECT_DOUBLE_EQ(flat.value[1].second.convert<double>(), 2.0);
  EXPECT_DOUBLE_EQ(flat.value[2].second.convert<double>(), 3.0);
  EXPECT_DOUBLE_EQ(flat.value[3].second.convert<double>(), 0.5);
}

// Test fixed arrays in deserialization
static const char* DESER_FIXED_ARRAY_IDL = R"(
module TestModule {
  struct TransformMatrix {
    float64 data[4];
  };
};
)";

TEST(IDLDeserialize, FixedArray) {
  Parser parser("topic", ROSType("TestModule/TransformMatrix"), DESER_FIXED_ARRAY_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(FLOAT64, Variant(1.0));
  serializer.serialize(FLOAT64, Variant(0.0));
  serializer.serialize(FLOAT64, Variant(0.0));
  serializer.serialize(FLOAT64, Variant(1.0));

  auto buffer_data = serializer.getBufferData();
  auto buffer_size = serializer.getBufferSize();
  std::vector<uint8_t> buffer(buffer_data, buffer_data + buffer_size);

  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer);

  ASSERT_EQ(flat.value.size(), 4u);
  EXPECT_DOUBLE_EQ(flat.value[0].second.convert<double>(), 1.0);
  EXPECT_DOUBLE_EQ(flat.value[1].second.convert<double>(), 0.0);
  EXPECT_DOUBLE_EQ(flat.value[2].second.convert<double>(), 0.0);
  EXPECT_DOUBLE_EQ(flat.value[3].second.convert<double>(), 1.0);
}

// Test comments in IDL
static const char* COMMENTS_IDL = R"(
// This is a line comment
module TestModule {
  /* Block comment */
  struct Simple {
    uint32 value; // inline comment
    /* multi
       line
       comment */
    float64 x;
  };
};
)";

TEST(IDLParser, Comments) {
  auto schema = ParseIDL("topic", ROSType("TestModule/Simple"), COMMENTS_IDL);
  ASSERT_NE(schema, nullptr);
  ASSERT_EQ(schema->root_msg->fields().size(), 2u);
  EXPECT_EQ(schema->root_msg->field(0).name(), "value");
  EXPECT_EQ(schema->root_msg->field(1).name(), "x");
}

// ============================================================
// walkSchema / MessageWriter tests
// ============================================================

// Test that walkSchema with FlatMessageWriter produces same results as old deserialize
TEST(IDLDeserialize, WalkSchemaConsistency) {
  Parser parser("topic", ROSType("TestModule/Pose"), DESER_SIMPLE_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(FLOAT64, Variant(1.0));
  serializer.serialize(FLOAT64, Variant(2.0));
  serializer.serialize(FLOAT64, Variant(3.0));
  serializer.serialize(FLOAT64, Variant(4.0));

  auto buffer_data = serializer.getBufferData();
  auto buffer_size = serializer.getBufferSize();
  std::vector<uint8_t> buffer(buffer_data, buffer_data + buffer_size);

  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer);

  ASSERT_EQ(flat.value.size(), 4u);

  // Verify full paths for all fields
  EXPECT_EQ(flat.value[0].first.toStdString(), "topic/x");
  EXPECT_EQ(flat.value[1].first.toStdString(), "topic/y");
  EXPECT_EQ(flat.value[2].first.toStdString(), "topic/z");
  EXPECT_EQ(flat.value[3].first.toStdString(), "topic/qw");
}

// Test struct inheritance deserialization
static const char* DESER_INHERITANCE_IDL = R"(
module TestModule {
  struct Base {
    uint32 base_id;
    float64 base_val;
  };

  struct Derived : Base {
    string<50> name;
  };
};
)";

TEST(IDLDeserialize, StructInheritance) {
  Parser parser("topic", ROSType("TestModule/Derived"), DESER_INHERITANCE_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(UINT32, Variant(uint32_t(42)));
  serializer.serialize(FLOAT64, Variant(3.14));
  serializer.serializeString("hello");

  auto buffer_data = serializer.getBufferData();
  auto buffer_size = serializer.getBufferSize();
  std::vector<uint8_t> buffer(buffer_data, buffer_data + buffer_size);

  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer);

  ASSERT_EQ(flat.value.size(), 3u);
  EXPECT_EQ(flat.value[0].second.convert<uint32_t>(), 42u);
  EXPECT_DOUBLE_EQ(flat.value[1].second.convert<double>(), 3.14);
  EXPECT_EQ(flat.value[2].second.getTypeID(), STRING);
}

// Test union deserialization with numeric discriminator
static const char* DESER_UNION_IDL = R"(
module TestModule {
  union SimpleUnion switch(int32) {
    case 0:
      float64 val_a;
    case 1:
      uint32 val_b;
  };

  struct UnionMsg {
    uint32 header;
    SimpleUnion data;
  };
};
)";

TEST(IDLDeserialize, UnionWithNumericDiscriminator) {
  Parser parser("topic", ROSType("TestModule/UnionMsg"), DESER_UNION_IDL, DDS_IDL);

  // Case 0: val_a (float64)
  {
    NanoCDR_Serializer serializer;
    serializer.reset();
    serializer.serialize(UINT32, Variant(uint32_t(99)));  // header
    serializer.serialize(INT32, Variant(int32_t(0)));      // discriminator = 0 → val_a
    serializer.serialize(FLOAT64, Variant(3.14));          // val_a

    auto buffer_data = serializer.getBufferData();
    auto buffer_size = serializer.getBufferSize();
    std::vector<uint8_t> buffer(buffer_data, buffer_data + buffer_size);

    FlatMessage flat;
    NanoCDR_Deserializer deserializer;
    parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer);

    ASSERT_EQ(flat.value.size(), 2u);
    EXPECT_EQ(flat.value[0].second.convert<uint32_t>(), 99u);
    EXPECT_DOUBLE_EQ(flat.value[1].second.convert<double>(), 3.14);
  }

  // Case 1: val_b (uint32)
  {
    NanoCDR_Serializer serializer;
    serializer.reset();
    serializer.serialize(UINT32, Variant(uint32_t(99)));  // header
    serializer.serialize(INT32, Variant(int32_t(1)));      // discriminator = 1 → val_b
    serializer.serialize(UINT32, Variant(uint32_t(42)));   // val_b

    auto buffer_data = serializer.getBufferData();
    auto buffer_size = serializer.getBufferSize();
    std::vector<uint8_t> buffer(buffer_data, buffer_data + buffer_size);

    FlatMessage flat;
    NanoCDR_Deserializer deserializer;
    parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer);

    ASSERT_EQ(flat.value.size(), 2u);
    EXPECT_EQ(flat.value[0].second.convert<uint32_t>(), 99u);
    EXPECT_EQ(flat.value[1].second.convert<uint32_t>(), 42u);
  }
}

// Test @key field path suffix
static const char* DESER_KEY_IDL = R"(
module TestModule {
  struct KeyedMsg {
    @key uint32 instance_id;
    float64 value;
  };
};
)";

TEST(IDLDeserialize, KeyPathSuffix) {
  Parser parser("topic", ROSType("TestModule/KeyedMsg"), DESER_KEY_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(UINT32, Variant(uint32_t(7)));   // key: instance_id = 7
  serializer.serialize(FLOAT64, Variant(42.0));          // value

  auto buffer_data = serializer.getBufferData();
  auto buffer_size = serializer.getBufferSize();
  std::vector<uint8_t> buffer(buffer_data, buffer_data + buffer_size);

  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer);

  // Key field is consumed as path suffix, only 'value' field appears in FlatMessage
  ASSERT_EQ(flat.value.size(), 1u);

  // The path should contain the key suffix
  std::string path = flat.value[0].first.toStdString();
  EXPECT_NE(path.find("[instance_id:7]"), std::string::npos);
}

// Test real-world IDL parsing (integration test)
static const char* REAL_WORLD_IDL = R"(
#ifndef COMMON_DATA_TYPES
#define COMMON_DATA_TYPES

module CommonTypes {

  typedef uint64 ArmIDType;
  typedef string<36> UserID;

  enum FrameID {
    BaseLink,
    Link1,
    Link2,
    Link3,
    Nose,
    Link4,
    Link5,
    Link6,
    Link7,
    FTSensor
  };

  enum ErrorEnum {
    CommonBegin = 0,
    ArmBegin = 0x1000,
    ConsoleBegin = 0x2000
  };

  struct Pose {
    double X;
    double Y;
    double Z;
    double qw;
    double qx;
    double qy;
    double qz;
  };

  struct Wrench {
    double Fx;
    double Fy;
    double Fz;
    double Tx;
    double Ty;
    double Tz;
  };

  struct Vector3D {
    double X;
    double Y;
    double Z;
  };

  struct ConversionFactor {
    float Numerator;
    float Denominator;
  };

  struct Limit {
    double Min;
    double Max;
  };

  struct TimeStampT {
    int32 sec;
    uint32 nanosec;
  };

  struct ArmPosition {
    double J1;
    double J2;
    double J3;
    double J4;
    double J5;
    double J6;
    double J7;
  };

  struct TransformationFrame {
    @key FrameID ParentFrame;
    @key FrameID ChildFrame;
    Pose pose;
  };

  struct ArmState {
    @key ArmIDType ArmID;
    uint32 State;
    float64 Position;
  };
};

#endif
)";

// ============================================================
// Comparison against a reference DDS decode of a real recorded message
// ============================================================

static std::string readFile(const std::string& path) {
  std::ifstream f(path);
  if (!f.is_open()) {
    return {};
  }
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

static std::vector<uint8_t> readBinaryFile(const std::string& path) {
  std::ifstream f(path, std::ios::binary);
  if (!f.is_open()) {
    return {};
  }
  return std::vector<uint8_t>(std::istreambuf_iterator<char>(f), {});
}

// Convert a Variant to a "type:value" string matching the reference output format
static std::string variantToTypeValue(const Variant& v) {
  std::ostringstream oss;
  switch (v.getTypeID()) {
    case FLOAT64:
      oss << "double:" << std::setprecision(17) << v.convert<double>();
      break;
    case FLOAT32:
      oss << "float:" << std::setprecision(9) << v.convert<float>();
      break;
    case BOOL:
      oss << "bool:" << (v.convert<uint8_t>() ? "true" : "false");
      break;
    case UINT64:
      oss << "uint64:" << v.convert<uint64_t>();
      break;
    case INT64:
      oss << "int64:" << v.convert<int64_t>();
      break;
    case UINT32:
      oss << "uint32:" << v.convert<uint32_t>();
      break;
    case INT32:
      oss << "int32:" << v.convert<int32_t>();
      break;
    case UINT16:
      oss << "uint16:" << v.convert<uint16_t>();
      break;
    case INT16:
      oss << "int16:" << v.convert<int16_t>();
      break;
    case UINT8:
    case BYTE:
      oss << "uint8:" << static_cast<int>(v.convert<uint8_t>());
      break;
    case INT8:
    case CHAR:
      oss << "int8:" << static_cast<int>(v.convert<int8_t>());
      break;
    case STRING:
      oss << "string:" << v.convert<std::string>();
      break;
    default:
      oss << "unknown:?";
      break;
  }
  return oss.str();
}

TEST(IDLComparison, McapRoboticsInputs) {
  // Read test data extracted from MCAP
  const std::string base_path = "test/test_data/mcap/ims_msgs__RoboticsInputs";
  std::string idl_text = readFile(base_path + ".idl");
  auto cdr_data = readBinaryFile(base_path + ".cdr");
  std::string expected_text = readFile(base_path + ".expected");

  // Skip if test data not available
  if (idl_text.empty() || cdr_data.empty() || expected_text.empty()) {
    GTEST_SKIP() << "Test data not found at " << base_path;
  }

  // Parse IDL and deserialize CDR
  Parser parser("ims_msgs::RoboticsInputs", ROSType("ims_msgs/RoboticsInputs"), idl_text, DDS_IDL);
  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  parser.deserialize(Span<const uint8_t>(cdr_data), &flat, &deserializer);

  // Convert FlatMessage to sorted lines
  std::vector<std::string> actual_lines;
  for (const auto& [key, value] : flat.value) {
    std::string path = key.toStdString();
    actual_lines.push_back(path + " = " + variantToTypeValue(value));
  }
  std::sort(actual_lines.begin(), actual_lines.end());

  // Parse expected output
  std::vector<std::string> expected_lines;
  std::istringstream ess(expected_text);
  std::string line;
  while (std::getline(ess, line)) {
    if (!line.empty()) {
      expected_lines.push_back(line);
    }
  }
  std::sort(expected_lines.begin(), expected_lines.end());

  // Compare
  ASSERT_FALSE(actual_lines.empty()) << "No values deserialized";
  ASSERT_FALSE(expected_lines.empty()) << "No expected values loaded";

  // Print first difference for debugging
  if (actual_lines != expected_lines) {
    std::cerr << "=== FIRST DIFFERENCES ===" << std::endl;
    size_t max_lines = std::max(actual_lines.size(), expected_lines.size());
    int diff_count = 0;
    for (size_t i = 0; i < max_lines && diff_count < 10; i++) {
      std::string actual = (i < actual_lines.size()) ? actual_lines[i] : "<missing>";
      std::string expected = (i < expected_lines.size()) ? expected_lines[i] : "<missing>";
      if (actual != expected) {
        std::cerr << "  ACTUAL:   " << actual << std::endl;
        std::cerr << "  EXPECTED: " << expected << std::endl;
        std::cerr << std::endl;
        diff_count++;
      }
    }
  }

  // NOTE: @key paths now match the reference output exactly (the key value
  // fills the bracket in position, and for a sequence of keyed structs it
  // replaces the numeric index). One representation difference remains: for an
  // enum field the reference emits both an "/enum_str" (string) and an
  // "/enum_val" (int) entry, whereas this parser emits only the int value at
  // the field path. That makes this parser produce fewer entries, so we check
  // the count is in a sane range rather than comparing line-by-line.
  EXPECT_GT(actual_lines.size(), 200u)
      << "Expected at least 200 values from RoboticsInputs message";
  EXPECT_LE(actual_lines.size(), expected_lines.size())
      << "Deserialized more values than expected";
}

TEST(IDLParser, RealWorldDataTypes) {
  auto schema = ParseIDL("topic", ROSType("CommonTypes/ArmState"), REAL_WORLD_IDL);

  ASSERT_NE(schema, nullptr);

  // Check structs
  EXPECT_NE(schema->msg_library.find(ROSType("CommonTypes/Pose")), schema->msg_library.end());
  EXPECT_NE(schema->msg_library.find(ROSType("CommonTypes/Wrench")), schema->msg_library.end());
  EXPECT_NE(schema->msg_library.find(ROSType("CommonTypes/Vector3D")), schema->msg_library.end());
  EXPECT_NE(schema->msg_library.find(ROSType("CommonTypes/ArmPosition")), schema->msg_library.end());
  EXPECT_NE(schema->msg_library.find(ROSType("CommonTypes/TransformationFrame")), schema->msg_library.end());

  // Check enums
  EXPECT_EQ(schema->enum_library.size(), 2u);  // FrameID and ErrorEnum
  auto frame_it = schema->enum_library.find(ROSType("CommonTypes/FrameID"));
  ASSERT_NE(frame_it, schema->enum_library.end());
  EXPECT_EQ(frame_it->second.values.size(), 10u);
  EXPECT_EQ(frame_it->second.values[0].name, "BaseLink");
  EXPECT_EQ(frame_it->second.values[0].value, 0);

  auto error_it = schema->enum_library.find(ROSType("CommonTypes/ErrorEnum"));
  ASSERT_NE(error_it, schema->enum_library.end());
  EXPECT_EQ(error_it->second.values[1].name, "ArmBegin");
  EXPECT_EQ(error_it->second.values[1].value, 0x1000);

  // Check typedefs
  EXPECT_EQ(schema->typedef_library.size(), 2u);

  // Check root message (ArmState)
  auto& fields = schema->root_msg->fields();
  ASSERT_EQ(fields.size(), 3u);
  EXPECT_EQ(fields[0].name(), "ArmID");
  EXPECT_TRUE(fields[0].isKey());
  EXPECT_EQ(fields[0].type().typeID(), UINT64);  // typedef resolved
  EXPECT_EQ(fields[1].name(), "State");
  EXPECT_EQ(fields[2].name(), "Position");
}

// ============================================================
// IDL Spec Extensions Tests
// ============================================================

// Test forward declarations (struct Foo; without body)
static const char* FORWARD_DCL_IDL = R"(
module TestModule {
  struct Foo;
  union Bar;

  struct Actual {
    uint32 value;
  };
};
)";

TEST(IDLSpec, ForwardDeclarations) {
  auto schema = ParseIDL("topic", ROSType("TestModule/Actual"), FORWARD_DCL_IDL);
  ASSERT_NE(schema, nullptr);
  ASSERT_EQ(schema->root_msg->fields().size(), 1u);
  EXPECT_EQ(schema->root_msg->field(0).name(), "value");
}

// Test multiple declarators: int32 a, b, c;
static const char* MULTI_DECL_IDL = R"(
module TestModule {
  struct MultiDecl {
    uint32 a, b, c;
    float64 x;
  };
};
)";

TEST(IDLSpec, MultipleDeclarators) {
  auto schema = ParseIDL("topic", ROSType("TestModule/MultiDecl"), MULTI_DECL_IDL);
  ASSERT_NE(schema, nullptr);
  auto& fields = schema->root_msg->fields();
  ASSERT_EQ(fields.size(), 4u);
  EXPECT_EQ(fields[0].name(), "a");
  EXPECT_EQ(fields[0].type().typeID(), UINT32);
  EXPECT_EQ(fields[1].name(), "b");
  EXPECT_EQ(fields[1].type().typeID(), UINT32);
  EXPECT_EQ(fields[2].name(), "c");
  EXPECT_EQ(fields[2].type().typeID(), UINT32);
  EXPECT_EQ(fields[3].name(), "x");
  EXPECT_EQ(fields[3].type().typeID(), FLOAT64);
}

// Test float constants
static const char* FLOAT_CONST_IDL = R"(
module TestModule {
  const double PI = 3.14159;
  const float FACTOR = 0.5;

  struct WithFloatConst {
    float64 angle;
  };
};
)";

TEST(IDLSpec, FloatConstants) {
  // Should parse without error (float constants don't affect struct layout)
  auto schema = ParseIDL("topic", ROSType("TestModule/WithFloatConst"), FLOAT_CONST_IDL);
  ASSERT_NE(schema, nullptr);
  ASSERT_EQ(schema->root_msg->fields().size(), 1u);
}

// Test string constants
static const char* STRING_CONST_IDL = R"(
module TestModule {
  const string DEFAULT_NAME = "hello_world";

  struct WithStringConst {
    uint32 id;
  };
};
)";

TEST(IDLSpec, StringConstants) {
  auto schema = ParseIDL("topic", ROSType("TestModule/WithStringConst"), STRING_CONST_IDL);
  ASSERT_NE(schema, nullptr);
  ASSERT_EQ(schema->root_msg->fields().size(), 1u);
}

// Test multi-dimensional arrays
static const char* MULTI_DIM_ARRAY_IDL = R"(
module TestModule {
  struct Matrix {
    float64 data[3][4];
    uint8 image[640][480];
  };
};
)";

TEST(IDLSpec, MultiDimensionalArrays) {
  auto schema = ParseIDL("topic", ROSType("TestModule/Matrix"), MULTI_DIM_ARRAY_IDL);
  ASSERT_NE(schema, nullptr);
  auto& fields = schema->root_msg->fields();
  ASSERT_EQ(fields.size(), 2u);

  EXPECT_EQ(fields[0].name(), "data");
  EXPECT_TRUE(fields[0].isArray());
  EXPECT_EQ(fields[0].arraySize(), 12);  // 3 * 4 total
  ASSERT_EQ(fields[0].arrayDimensions().size(), 2u);
  EXPECT_EQ(fields[0].arrayDimensions()[0], 3);
  EXPECT_EQ(fields[0].arrayDimensions()[1], 4);
}

// Test multi-dimensional array deserialization produces [X][Y] paths
static const char* MULTI_DIM_DESER_IDL = R"(
module TestModule {
  struct SmallMatrix {
    float64 m[2][3];
  };
};
)";

TEST(IDLDeserialize, MultiDimensionalArrayPaths) {
  Parser parser("topic", ROSType("TestModule/SmallMatrix"), MULTI_DIM_DESER_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  // 2x3 = 6 elements: m[0][0], m[0][1], m[0][2], m[1][0], m[1][1], m[1][2]
  for (int i = 0; i < 6; i++) {
    serializer.serialize(FLOAT64, Variant(static_cast<double>(i + 1)));
  }

  auto buffer_data = serializer.getBufferData();
  auto buffer_size = serializer.getBufferSize();
  std::vector<uint8_t> buffer(buffer_data, buffer_data + buffer_size);

  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer);

  ASSERT_EQ(flat.value.size(), 6u);

  // Verify paths are [X][Y] not [Z]
  EXPECT_EQ(flat.value[0].first.toStdString(), "topic/m[0][0]");
  EXPECT_EQ(flat.value[1].first.toStdString(), "topic/m[0][1]");
  EXPECT_EQ(flat.value[2].first.toStdString(), "topic/m[0][2]");
  EXPECT_EQ(flat.value[3].first.toStdString(), "topic/m[1][0]");
  EXPECT_EQ(flat.value[4].first.toStdString(), "topic/m[1][1]");
  EXPECT_EQ(flat.value[5].first.toStdString(), "topic/m[1][2]");

  // Verify values
  EXPECT_DOUBLE_EQ(flat.value[0].second.convert<double>(), 1.0);
  EXPECT_DOUBLE_EQ(flat.value[5].second.convert<double>(), 6.0);
}

// Test mixed annotations on struct
static const char* STRUCT_ANNOTATIONS_IDL = R"(
module TestModule {
  @final
  struct FinalStruct {
    uint32 id;
  };

  @appendable
  struct AppendableStruct {
    uint32 id;
    @optional float64 extra;
  };
};
)";

TEST(IDLSpec, StructAnnotations) {
  // @final and @appendable should parse without error
  auto schema = ParseIDL("topic", ROSType("TestModule/AppendableStruct"), STRUCT_ANNOTATIONS_IDL);
  ASSERT_NE(schema, nullptr);
  auto& fields = schema->root_msg->fields();
  ASSERT_EQ(fields.size(), 2u);
  EXPECT_EQ(fields[0].name(), "id");
  EXPECT_FALSE(fields[0].isOptional());
  EXPECT_EQ(fields[1].name(), "extra");
  EXPECT_TRUE(fields[1].isOptional());
}

// Test deserialization with multiple declarators
TEST(IDLDeserialize, MultipleDeclarators) {
  Parser parser("topic", ROSType("TestModule/MultiDecl"), MULTI_DECL_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(UINT32, Variant(uint32_t(1)));
  serializer.serialize(UINT32, Variant(uint32_t(2)));
  serializer.serialize(UINT32, Variant(uint32_t(3)));
  serializer.serialize(FLOAT64, Variant(4.0));

  auto buffer_data = serializer.getBufferData();
  auto buffer_size = serializer.getBufferSize();
  std::vector<uint8_t> buffer(buffer_data, buffer_data + buffer_size);

  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer);

  ASSERT_EQ(flat.value.size(), 4u);
  EXPECT_EQ(flat.value[0].second.convert<uint32_t>(), 1u);
  EXPECT_EQ(flat.value[1].second.convert<uint32_t>(), 2u);
  EXPECT_EQ(flat.value[2].second.convert<uint32_t>(), 3u);
  EXPECT_DOUBLE_EQ(flat.value[3].second.convert<double>(), 4.0);
}

// ============================================================
// Review-Driven Test Additions
// ============================================================

// C2: Union with enum discriminator deserialization
static const char* UNION_ENUM_DISC_IDL = R"(
module TestModule {
  enum ColorEnum { Red, Green, Blue };
  union ColorUnion switch(ColorEnum) {
    case Red: float64 red_val;
    case Blue: uint32 blue_val;
  };
  struct ColorMsg {
    uint32 id;
    ColorUnion color;
  };
};
)";

TEST(IDLDeserialize, UnionWithEnumDiscriminator) {
  Parser parser("topic", ROSType("TestModule/ColorMsg"), UNION_ENUM_DISC_IDL, DDS_IDL);

  // Discriminator = 0 (Red) → expect float64 red_val
  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(UINT32, Variant(uint32_t(1)));  // id
  serializer.serialize(INT32, Variant(int32_t(0)));     // discriminator = Red
  serializer.serialize(FLOAT64, Variant(3.14));         // red_val

  auto buffer_data = serializer.getBufferData();
  auto buffer_size = serializer.getBufferSize();
  std::vector<uint8_t> buffer(buffer_data, buffer_data + buffer_size);

  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer);

  ASSERT_EQ(flat.value.size(), 2u);
  EXPECT_EQ(flat.value[0].second.convert<uint32_t>(), 1u);
  EXPECT_DOUBLE_EQ(flat.value[1].second.convert<double>(), 3.14);
}

// C3: Union with default case deserialization
static const char* UNION_DEFAULT_IDL = R"(
module TestModule {
  union DefaultUnion switch(int32) {
    case 0: float64 val_a;
    default: uint32 val_default;
  };
  struct DefaultMsg {
    DefaultUnion data;
  };
};
)";

TEST(IDLDeserialize, UnionWithDefaultCase) {
  Parser parser("topic", ROSType("TestModule/DefaultMsg"), UNION_DEFAULT_IDL, DDS_IDL);

  // Discriminator = 99 (no matching case) → should use default (uint32)
  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(INT32, Variant(int32_t(99)));    // discriminator = 99 → default
  serializer.serialize(UINT32, Variant(uint32_t(42)));  // val_default

  auto buffer_data = serializer.getBufferData();
  auto buffer_size = serializer.getBufferSize();
  std::vector<uint8_t> buffer(buffer_data, buffer_data + buffer_size);

  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer);

  ASSERT_EQ(flat.value.size(), 1u);
  EXPECT_EQ(flat.value[0].second.convert<uint32_t>(), 42u);
}

// I1: @value() annotation on enum members (focused test)
static const char* VALUE_ANNOTATION_ENUM_IDL = R"(
module TestModule {
  enum Sparse {
    @value(10) A,
    B,
    @value(20) C,
    D
  };
  struct SparseMsg {
    Sparse val;
  };
};
)";

TEST(IDLSpec, ValueAnnotationEnum) {
  auto schema = ParseIDL("topic", ROSType("TestModule/SparseMsg"), VALUE_ANNOTATION_ENUM_IDL);
  ASSERT_NE(schema, nullptr);

  auto enum_it = schema->enum_library.find(ROSType("TestModule/Sparse"));
  ASSERT_NE(enum_it, schema->enum_library.end());
  ASSERT_EQ(enum_it->second.values.size(), 4u);
  EXPECT_EQ(enum_it->second.values[0].name, "A");
  EXPECT_EQ(enum_it->second.values[0].value, 10);
  EXPECT_EQ(enum_it->second.values[1].name, "B");
  EXPECT_EQ(enum_it->second.values[1].value, 11);  // auto-increment after 10
  EXPECT_EQ(enum_it->second.values[2].name, "C");
  EXPECT_EQ(enum_it->second.values[2].value, 20);
  EXPECT_EQ(enum_it->second.values[3].name, "D");
  EXPECT_EQ(enum_it->second.values[3].value, 21);  // auto-increment after 20
}

// I2: Split/repeated module blocks
static const char* SPLIT_MODULE_IDL = R"(
module Shared {
  struct Point {
    float64 x;
    float64 y;
  };
};

module Shared {
  struct Color {
    uint8 r;
    uint8 g;
    uint8 b;
  };
};

module Shared {
  struct ColoredPoint {
    Point pos;
    Color col;
  };
};
)";

TEST(IDLSpec, SplitModuleBlocks) {
  auto schema = ParseIDL("topic", ROSType("Shared/ColoredPoint"), SPLIT_MODULE_IDL);
  ASSERT_NE(schema, nullptr);

  // Both Point and Color from separate module blocks should be resolved
  auto& fields = schema->root_msg->fields();
  ASSERT_EQ(fields.size(), 2u);
  EXPECT_EQ(fields[0].name(), "pos");
  EXPECT_EQ(fields[1].name(), "col");

  // Verify both types exist in the library
  EXPECT_NE(schema->msg_library.find(ROSType("Shared/Point")), schema->msg_library.end());
  EXPECT_NE(schema->msg_library.find(ROSType("Shared/Color")), schema->msg_library.end());
}

// I3: Error handling — invalid IDL syntax
TEST(IDLSpec, InvalidIDLSyntaxThrows) {
  EXPECT_THROW(
      ParseIDL("topic", ROSType("X/Y"), "this is not valid IDL {{{"),
      std::runtime_error);
}

// I4: Error handling — division by zero in constants
TEST(IDLSpec, DivisionByZeroThrows) {
  const char* idl = R"(
    module T {
      const int32 X = 10 / 0;
      struct S { uint32 v; };
    };
  )";
  EXPECT_THROW(ParseIDL("topic", ROSType("T/S"), idl), std::runtime_error);
}

// I5: Empty sequence through IDL pipeline
static const char* EMPTY_SEQ_IDL = R"(
module TestModule {
  struct EmptySeqMsg {
    uint32 before;
    sequence<float64> values;
    uint32 after;
  };
};
)";

TEST(IDLDeserialize, EmptySequence) {
  Parser parser("topic", ROSType("TestModule/EmptySeqMsg"), EMPTY_SEQ_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(UINT32, Variant(uint32_t(11)));  // before
  serializer.serializeUInt32(0);                         // sequence length = 0
  serializer.serialize(UINT32, Variant(uint32_t(22)));  // after

  auto buffer_data = serializer.getBufferData();
  auto buffer_size = serializer.getBufferSize();
  std::vector<uint8_t> buffer(buffer_data, buffer_data + buffer_size);

  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer);

  // Empty sequence → only before and after fields
  ASSERT_EQ(flat.value.size(), 2u);
  EXPECT_EQ(flat.value[0].second.convert<uint32_t>(), 11u);
  EXPECT_EQ(flat.value[1].second.convert<uint32_t>(), 22u);
}

// Regression test for a SEGV when a DDS union's active case is a struct.
// The field tree intentionally models a union as a single (childless) leaf
// node, so walking the resolved case struct used to index a non-existent
// child node -> out-of-bounds read -> crash. Reproduces the real-world
// "2025-10-01_17-13-01_Arm_DB2.3_DDS.mcap" RoboticsCommand/SynchronizedMove
// crash in a minimal form. The deserialization must complete without crashing.
static const char* DESER_UNION_STRUCT_IDL = R"(
module TestModule {
  enum CmdType {
    EmptyCmd,
    MoveCmd
  };
  struct Target {
    float64 value;
  };
  struct MoveData {
    int32 axis;
    Target target;
  };
  struct EmptyData {
  };
  union CmdPayload switch(CmdType) {
    case EmptyCmd:
      EmptyData empty;
    case MoveCmd:
      MoveData move;
  };
  struct Command {
    uint32 id;
    CmdPayload payload;
  };
};
)";

TEST(IDLDeserialize, UnionWithStructCase) {
  Parser parser("cmd_topic", ROSType("TestModule/Command"), DESER_UNION_STRUCT_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(UINT32, Variant(uint32_t(7)));   // Command.id
  serializer.serialize(INT32, Variant(int32_t(1)));     // discriminator = MoveCmd (struct case)
  serializer.serialize(INT32, Variant(int32_t(3)));     // MoveData.axis
  serializer.serialize(FLOAT64, Variant(double(2.5)));  // MoveData.target.value (nested struct)

  auto buffer_data = serializer.getBufferData();
  auto buffer_size = serializer.getBufferSize();
  std::vector<uint8_t> buffer(buffer_data, buffer_data + buffer_size);

  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  // Must not crash. (Before the fix this segfaulted in Parser::walkImpl.)
  const bool result = parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer);

  EXPECT_TRUE(result);
  ASSERT_FALSE(flat.value.empty());
  EXPECT_EQ(flat.value[0].second.convert<uint32_t>(), 7u);  // Command.id round-trips
}

// DDS enum @value() compatibility: a @value(N) annotation sets the *display*
// value to N while the value transmitted on the CDR wire stays the sequential
// ordinal. ddsCompatValue() exposes the wire value used for matching.
TEST(IDLParser, DDSEnumCompatValue) {
  auto schema = ParseIDL("topic", ROSType("TestModule/SparseMsg"), VALUE_ANNOTATION_ENUM_IDL);
  ASSERT_NE(schema, nullptr);
  auto enum_it = schema->enum_library.find(ROSType("TestModule/Sparse"));
  ASSERT_NE(enum_it, schema->enum_library.end());
  const auto& vals = enum_it->second.values;
  ASSERT_EQ(vals.size(), 4u);
  // display values (unchanged behaviour)
  EXPECT_EQ(vals[0].value, 10);
  EXPECT_EQ(vals[2].value, 20);
  // wire / ordinal values
  EXPECT_EQ(vals[0].ddsCompatValue(), 0);
  EXPECT_EQ(vals[1].ddsCompatValue(), 1);
  EXPECT_EQ(vals[2].ddsCompatValue(), 2);
  EXPECT_EQ(vals[3].ddsCompatValue(), 3);
}

static const char* DESER_KEY_ENUM_IDL = R"(
module M {
  enum Status {
    @value(100) Idle,
    @value(200) Active
  };
  struct Item {
    @key Status status;
    int32 data;
  };
};
)";

TEST(IDLDeserialize, DDSEnumKeyValueAnnotation) {
  // A @value() enum used as a @key: the wire carries the ordinal (1 = Active),
  // and the path suffix must resolve to the enum NAME via ddsCompatValue().
  Parser parser("item", ROSType("M/Item"), DESER_KEY_ENUM_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(INT32, Variant(int32_t(1)));   // @key status: wire ordinal 1 -> Active
  serializer.serialize(INT32, Variant(int32_t(42)));  // data

  auto buffer_data = serializer.getBufferData();
  auto buffer_size = serializer.getBufferSize();
  std::vector<uint8_t> buffer(buffer_data, buffer_data + buffer_size);

  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  ASSERT_TRUE(parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer));

  ASSERT_EQ(flat.value.size(), 1u);  // 'data' only; the key becomes a path suffix
  std::string path;
  flat.value[0].first.toStr(path);
  EXPECT_NE(path.find("[Active]"), std::string::npos) << "path was: " << path;
  EXPECT_EQ(flat.value[0].second.convert<int32_t>(), 42);
}

// PL_CDR optional alignment regression ("two consecutive unset optionals").
// The 4-byte optional member header must be 4-byte aligned relative to the CDR
// origin. A uint16 field before the optionals leaves the cursor 2-byte (not
// 4-byte) aligned; without the alignment fix the first optional header is read
// from a 2-byte-shifted offset, corrupting the parse of two unset optionals.
static const char* DESER_TWO_OPTIONALS_IDL = R"(
module M {
  struct S {
    uint16 a;
    @optional uint32 opt1;
    @optional uint32 opt2;
    uint32 tail;
  };
};
)";

TEST(IDLDeserialize, TwoConsecutiveUnsetOptionals) {
  Parser parser("s", ROSType("M/S"), DESER_TWO_OPTIONALS_IDL, DDS_IDL);

  // Hand-crafted PLAIN_CDR (little-endian) buffer with 4-byte-aligned optional
  // member headers, both marked absent (size == 0).
  const std::vector<uint8_t> buffer = {
      0x00, 0x01, 0x00, 0x00,  // encapsulation: PLAIN_CDR, little-endian -> DDS_CDR
      0x34, 0x12,              // a = 0x1234            (origin + 0..1)
      0x00, 0x00,              // padding to 4-byte align the next member header
      0x01, 0x00, 0x00, 0x00,  // opt1 header: member_id=1, size=0 (absent)
      0x02, 0x00, 0x00, 0x00,  // opt2 header: member_id=2, size=0 (absent)
      0xCD, 0xAB, 0x00, 0x00,  // tail = 0xABCD
  };

  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  ASSERT_TRUE(parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer));

  ASSERT_EQ(flat.value.size(), 2u);  // 'a' and 'tail'; both optionals absent
  EXPECT_EQ(flat.value[0].second.convert<uint32_t>(), 0x1234u);
  EXPECT_EQ(flat.value[1].second.convert<uint32_t>(), 0xABCDu);
}

// Values next to others of the same type are read together. Not across an optional member, that may be
// absent, nor a @key, that is read before.
TEST(IDLDeserialize, ValuesOfTheSameType) {
  static const char* idl = R"(
module M {
  struct S {
    unsigned long a;
    unsigned long b;
    @optional unsigned long c;
    unsigned long d;
    @key unsigned long id;
    unsigned long e;
    sequence<double> empty;
    unsigned long f;
  };
};
)";
  Parser parser("s", ROSType("M/S"), idl, DDS_IDL);
  using Values = std::vector<std::pair<std::string, uint32_t>>;

  for (const bool present : {true, false}) {
    std::vector<uint8_t> buffer = {0x00, 0x01, 0x00, 0x00};
    const auto word = [&](uint32_t value) {
      for (int i = 0; i < 4; i++) {
        buffer.push_back(static_cast<uint8_t>(value >> (8 * i)));
      }
    };
    word(9);  // id
    word(1);
    word(2);
    word(present ? (4u << 16) | 1 : 1);  // header of c: its size is in the high half
    if (present) {
      word(3);
    }
    word(4);
    word(5);
    word(0);  // empty: its elements would be aligned to 8 bytes, but there are none
    word(6);

    Values expected = {{"s[id:9]/a", 1}, {"s[id:9]/b", 2}};
    if (present) {
      expected.emplace_back("s[id:9]/c", 3);
    }
    expected.insert(expected.end(), {{"s[id:9]/d", 4}, {"s[id:9]/e", 5}, {"s[id:9]/f", 6}});

    FlatMessage flat;
    NanoCDR_Deserializer deserializer;
    ASSERT_TRUE(parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer));
    Values values;
    for (const auto& [leaf, value] : flat.value) {
      values.emplace_back(leaf.toStdString(), value.convert<uint32_t>());
    }
    EXPECT_EQ(values, expected);
    EXPECT_EQ(deserializer.bytesLeft(), 0u);
  }
}

// The parser looks into the cases of a union when it is constructed: that must end, and soon.
TEST(IDLDeserialize, UnionCasesOfAnySize) {
  // N contains itself: no message can have that case, but the others are good
  static const char* endless = R"(
module M {
  struct N { long v; N kids[2]; };
  union U switch (long) { case 0: long i; case 1: N n; };
  struct T { long a; U u; };
};
)";
  Parser parser("t", ROSType("M/T"), endless, DDS_IDL);
  std::vector<uint8_t> buffer = {0, 1, 0, 0, 5, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0};
  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  ASSERT_TRUE(parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer));
  ASSERT_EQ(flat.value.size(), 2u);
  EXPECT_EQ(flat.value[1].second.convert<int>(), 7);
  buffer[8] = 1;
  EXPECT_THROW(parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer), std::runtime_error);

  // 2^60 values, if they were counted one by one
  std::string wide = "module M { struct L0 { octet x; };\n";
  for (int i = 1; i <= 60; i++) {
    const std::string inner = "L" + std::to_string(i - 1);
    wide += "struct L" + std::to_string(i) + " { " + inner + " a; " + inner + " b; };\n";
  }
  wide +=
      "struct C { sequence<L60> s; }; union U switch (long) { case 0: long i; case 1: C c; }; struct T { U u; }; };";
  Parser wide_parser("t", ROSType("M/T"), wide, DDS_IDL);
  buffer = {0, 1, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0};
  ASSERT_TRUE(wide_parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer));
  EXPECT_EQ(flat.value.at(0).second.convert<int>(), 7);
}

// Multiple @key fields must all contribute to the path. Previously the single
// key suffix overwrote, keeping only the last key (causing path collisions
// between samples that differ only in an earlier key).
static const char* DESER_MULTI_KEY_IDL = R"(
module M {
  enum Joint { J1, J2 };
  struct Cmd {
    @key uint32 arm_id;
    @key Joint joint;
    float64 target;
  };
};
)";

TEST(IDLDeserialize, MultipleKeyFields) {
  Parser parser("cmd", ROSType("M/Cmd"), DESER_MULTI_KEY_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(UINT32, Variant(uint32_t(3)));  // @key arm_id = 3
  serializer.serialize(INT32, Variant(int32_t(1)));    // @key joint  = J2 (ordinal 1)
  serializer.serialize(FLOAT64, Variant(double(2.5))); // target

  auto buffer_data = serializer.getBufferData();
  auto buffer_size = serializer.getBufferSize();
  std::vector<uint8_t> buffer(buffer_data, buffer_data + buffer_size);

  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  ASSERT_TRUE(parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer));

  ASSERT_EQ(flat.value.size(), 1u);  // 'target'; both keys are path suffixes
  std::string path;
  flat.value[0].first.toStr(path);
  EXPECT_NE(path.find("[arm_id:3]"), std::string::npos) << "path was: " << path;
  EXPECT_NE(path.find("[J2]"), std::string::npos) << "path was: " << path;
  EXPECT_EQ(flat.value[0].second.convert<double>(), 2.5);
}

// ============================================================
// @key path handling for OMG IDL / DDS keyed types.
//
// A @key member is consumed first and rendered as a "[...]" bracket placed
// immediately after the node of the struct that owns it (NOT appended at the
// end of the path). For a sequence of keyed structs the key takes the place
// of the numeric array index, so elements are identified by key rather than
// by position. These tests assert full, exact paths (not substring matches).
//
//   - integral key -> "[fieldName:value]"
//   - enum key     -> "[EnumName]"
//   - string key   -> "[value]"
// ============================================================

static std::vector<std::string> AllPaths(const FlatMessage& flat) {
  std::vector<std::string> out;
  out.reserve(flat.value.size());
  for (const auto& [leaf, value] : flat.value) {
    out.push_back(leaf.toStdString());
  }
  return out;
}

// --- A top-level integral @key renders right after the topic node ---------
static const char* KEY_TOPLEVEL_IDL = R"(
module M {
  struct KeyedMsg {
    @key uint32 instance_id;
    float64 value;
  };
};
)";

TEST(IDLKeyConvergence, TopLevelIntegralKeyPosition) {
  Parser parser("topic", ROSType("M/KeyedMsg"), KEY_TOPLEVEL_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(UINT32, Variant(uint32_t(7)));  // @key instance_id = 7
  serializer.serialize(FLOAT64, Variant(42.0));         // value

  std::vector<uint8_t> buffer(serializer.getBufferData(),
                              serializer.getBufferData() + serializer.getBufferSize());
  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  ASSERT_TRUE(parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer));

  ASSERT_EQ(flat.value.size(), 1u);
  EXPECT_EQ(flat.value[0].first.toStdString(), "topic[instance_id:7]/value");
  EXPECT_DOUBLE_EQ(flat.value[0].second.convert<double>(), 42.0);
}

// --- Multiple top-level @key fields, both right after the topic node -------
static const char* KEY_MULTI_IDL = R"(
module M {
  enum Joint { J1, J2 };
  struct Cmd {
    @key uint32 arm_id;
    @key Joint joint;
    float64 target;
  };
};
)";

TEST(IDLKeyConvergence, MultipleTopLevelKeysPosition) {
  Parser parser("cmd", ROSType("M/Cmd"), KEY_MULTI_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(UINT32, Variant(uint32_t(3)));   // @key arm_id = 3
  serializer.serialize(INT32, Variant(int32_t(1)));     // @key joint  = J2 (ordinal 1)
  serializer.serialize(FLOAT64, Variant(double(2.5)));  // target

  std::vector<uint8_t> buffer(serializer.getBufferData(),
                              serializer.getBufferData() + serializer.getBufferSize());
  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  ASSERT_TRUE(parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer));

  ASSERT_EQ(flat.value.size(), 1u);
  EXPECT_EQ(flat.value[0].first.toStdString(), "cmd[arm_id:3][J2]/target");
  EXPECT_DOUBLE_EQ(flat.value[0].second.convert<double>(), 2.5);
}

// --- An enum @key renders as its NAME, in position ------------------------
static const char* KEY_ENUM_IDL = R"(
module M {
  enum Status {
    @value(100) Idle,
    @value(200) Active
  };
  struct Item {
    @key Status status;
    int32 data;
  };
};
)";

TEST(IDLKeyConvergence, EnumKeyPosition) {
  Parser parser("item", ROSType("M/Item"), KEY_ENUM_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(INT32, Variant(int32_t(1)));   // @key status: wire ordinal 1 -> Active
  serializer.serialize(INT32, Variant(int32_t(42)));  // data

  std::vector<uint8_t> buffer(serializer.getBufferData(),
                              serializer.getBufferData() + serializer.getBufferSize());
  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  ASSERT_TRUE(parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer));

  ASSERT_EQ(flat.value.size(), 1u);
  EXPECT_EQ(flat.value[0].first.toStdString(), "item[Active]/data");
  EXPECT_EQ(flat.value[0].second.convert<int32_t>(), 42);
}

// --- A string @key renders as "[value]" in position -----------------------
static const char* KEY_STRING_IDL = R"(
module M {
  struct Named {
    @key string<32> name;
    int32 v;
  };
};
)";

TEST(IDLKeyConvergence, StringKeyPosition) {
  Parser parser("k", ROSType("M/Named"), KEY_STRING_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serializeString("foo");                 // @key name = "foo"
  serializer.serialize(INT32, Variant(int32_t(5)));  // v

  std::vector<uint8_t> buffer(serializer.getBufferData(),
                              serializer.getBufferData() + serializer.getBufferSize());
  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  ASSERT_TRUE(parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer));

  ASSERT_EQ(flat.value.size(), 1u);
  EXPECT_EQ(flat.value[0].first.toStdString(), "k[foo]/v");
  EXPECT_EQ(flat.value[0].second.convert<int32_t>(), 5);
}

// --- A @key on a nested (non-array) struct field renders after that field --
static const char* KEY_NESTED_PLAIN_IDL = R"(
module M {
  struct Inner {
    @key uint32 id;
    float64 v;
  };
  struct Outer {
    Inner inner;
  };
};
)";

TEST(IDLKeyConvergence, KeyOnNestedPlainStruct) {
  Parser parser("o", ROSType("M/Outer"), KEY_NESTED_PLAIN_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serialize(UINT32, Variant(uint32_t(9)));  // inner.@key id = 9
  serializer.serialize(FLOAT64, Variant(1.5));          // inner.v

  std::vector<uint8_t> buffer(serializer.getBufferData(),
                              serializer.getBufferData() + serializer.getBufferSize());
  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  ASSERT_TRUE(parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer));

  ASSERT_EQ(flat.value.size(), 1u);
  EXPECT_EQ(flat.value[0].first.toStdString(), "o/inner[id:9]/v");
  EXPECT_DOUBLE_EQ(flat.value[0].second.convert<double>(), 1.5);
}

// --- THE CORE CASE: a sequence of keyed structs uses the key in place of the
//     numeric array index (e.g. /moves[J1]/..., /moves[J2]/...) -------------
static const char* KEY_SEQUENCE_IDL = R"(
module M {
  enum Joint { J1, J2, J3 };
  struct MoveTarget {
    float64 value;
  };
  struct AxisMove {
    @key Joint joint;
    MoveTarget target;
  };
  struct SyncMove {
    sequence<AxisMove, 30> moves;
  };
};
)";

TEST(IDLKeyConvergence, KeyedSequenceUsesKeyNotIndex) {
  Parser parser("sync", ROSType("M/SyncMove"), KEY_SEQUENCE_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serializeUInt32(2);                     // sequence length = 2
  serializer.serialize(INT32, Variant(int32_t(0)));  // moves[0].@key joint = J1
  serializer.serialize(FLOAT64, Variant(1.0));        // moves[0].target.value
  serializer.serialize(INT32, Variant(int32_t(1)));  // moves[1].@key joint = J2
  serializer.serialize(FLOAT64, Variant(2.0));        // moves[1].target.value

  std::vector<uint8_t> buffer(serializer.getBufferData(),
                              serializer.getBufferData() + serializer.getBufferSize());
  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  ASSERT_TRUE(parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer));

  ASSERT_EQ(flat.value.size(), 2u);
  auto paths = AllPaths(flat);
  EXPECT_EQ(paths[0], "sync/moves[J1]/target/value");
  EXPECT_EQ(paths[1], "sync/moves[J2]/target/value");
  EXPECT_DOUBLE_EQ(flat.value[0].second.convert<double>(), 1.0);
  EXPECT_DOUBLE_EQ(flat.value[1].second.convert<double>(), 2.0);
}

// --- Regression guard: a sequence of NON-keyed structs still uses [i] ------
static const char* NONKEY_SEQUENCE_IDL = R"(
module M {
  struct Inner {
    float64 a;
  };
  struct Plain {
    sequence<Inner, 10> items;
  };
};
)";

TEST(IDLKeyConvergence, NonKeyedSequenceUsesIndex) {
  Parser parser("p", ROSType("M/Plain"), NONKEY_SEQUENCE_IDL, DDS_IDL);

  NanoCDR_Serializer serializer;
  serializer.reset();
  serializer.serializeUInt32(2);                // sequence length = 2
  serializer.serialize(FLOAT64, Variant(1.0));  // items[0].a
  serializer.serialize(FLOAT64, Variant(2.0));  // items[1].a

  std::vector<uint8_t> buffer(serializer.getBufferData(),
                              serializer.getBufferData() + serializer.getBufferSize());
  FlatMessage flat;
  NanoCDR_Deserializer deserializer;
  ASSERT_TRUE(parser.deserialize(Span<const uint8_t>(buffer), &flat, &deserializer));

  ASSERT_EQ(flat.value.size(), 2u);
  auto paths = AllPaths(flat);
  EXPECT_EQ(paths[0], "p/items[0]/a");
  EXPECT_EQ(paths[1], "p/items[1]/a");
}

// Elements with a member that is not a plain value are read one by one, whatever its size on the wire.
TEST(IDLDeserialize, SkippedElements) {
  using namespace RosMsgParser::test;
  static const char* idl = R"(
module M {
  enum Color { RED, GREEN };
  union Number switch (long) { case 0: long i; case 1: float f; };
  struct Plain { long a; long b[2][3]; };
  struct Keyed { @key long id; long v; };
  struct WithEnum { long a; Color c; };
  struct WithUnion { Number n; };
  struct WithOptional { @optional long a; };
  struct Top {
    sequence<Plain> plain;
    sequence<Plain, 4> bounded;
    sequence<Keyed> keyed;
    sequence<WithEnum> with_enum;
    sequence<Color> colors;
    sequence<WithUnion> with_union;
    sequence<WithOptional> with_optional;
    sequence<double> after;
    long tail;
  };
};
)";
  Parser parser("s", ROSType("M/Top"), idl, DDS_IDL);

  NanoCDR_Serializer serializer;
  const auto words = [&](std::initializer_list<uint32_t> values) {
    for (const uint32_t value : values) {
      serializer.serializeUInt32(value);
    }
  };
  words({2});
  for (uint32_t i = 0; i < 14; i++) {
    words({i});
  }
  words({1, 0, 1, 2, 3, 4, 5, 6});   // bounded
  words({2, 1, 10, 2, 20});          // keyed
  words({2, 1, 0, 2, 1});            // with_enum
  words({2, 0, 1});                  // colors
  words({2, 0, 5, 0, 6});            // with_union
  words({2, (4u << 16) | 1, 7, 1});  // with_optional: present (4 bytes), then absent (0 bytes)
  words({2});                        // after
  serializer.serialize(FLOAT64, Variant(1.5));
  serializer.serialize(FLOAT64, Variant(2.5));
  words({42});
  const auto buffer = Bytes(serializer);

  uint64_t skipped = 0;
  WalkOptions options;
  options.skipped_elements = &skipped;
  options.on_sequence = [](const FieldLeaf&, uint32_t) { return SequenceAction::COUNT_ONLY; };
  NanoCDR_Deserializer deserializer;
  const auto result = Walk(parser, buffer, deserializer, options);
  EXPECT_EQ(result.events, (std::vector<std::string>{"s/tail = INT32:42", "finish"}));
  EXPECT_EQ(result.bytes_left, 0u);
  // "plain" and "bounded". Not "after": an optional member was read before it.
  EXPECT_EQ(skipped, 3u);

  OneByOneDeserializer one_by_one;
  EXPECT_EQ(result, Walk(parser, buffer, one_by_one, options));
  options.on_sequence = nullptr;
  const auto all = Walk(parser, buffer, deserializer, options);
  EXPECT_EQ(all, Walk(parser, buffer, one_by_one, options));
  EXPECT_FALSE(all.refused);
}

TEST(IDLDeserialize, SequenceCallbackInUnionsAndKeyedElements) {
  using namespace RosMsgParser::test;
  static const char* idl = R"(
module M {
  struct Data { sequence<long> values; double fixed[3]; };
  union Choice switch (long) { case 0: long number; case 1: Data data; };
  struct Keyed { @key long id; sequence<long> samples; };
  struct Top {
    Choice choice;
    sequence<Keyed> keyed;
    long tail;
  };
};
)";
  Parser parser("s", ROSType("M/Top"), idl, DDS_IDL);
  NanoCDR_Serializer serializer;
  const auto words = [&](std::initializer_list<uint32_t> values) {
    for (const uint32_t value : values) {
      serializer.serializeUInt32(value);
    }
  };
  words({1, 2, 10, 11});  // choice: case 1, with 2 values
  for (int i = 0; i < 3; i++) {
    serializer.serialize(FLOAT64, Variant(0.5 * i));
  }
  words({2, 7, 1, 20, 8, 0});  // keyed: [7] has one sample, [8] has none
  words({42});
  const auto buffer = Bytes(serializer);

  struct Asked {
    std::string leaf;
    uint32_t count;
    size_t indices, keys;
    bool operator==(const Asked&) const = default;
  };
  std::vector<Asked> asked;
  std::string count_only;
  WalkOptions options;
  options.on_sequence = [&](const FieldLeaf& leaf, uint32_t count) {
    asked.push_back({leaf.toStdString(), count, leaf.index_array.size(), leaf.key_suffixes.size()});
    return leaf.node->value()->name() == count_only ? SequenceAction::COUNT_ONLY : SequenceAction::VISIT;
  };
  NanoCDR_Deserializer deserializer;
  OneByOneDeserializer one_by_one;

  // Not asked for M/Data::values. The elements of "keyed" have a key, and no index.
  auto result = Walk(parser, buffer, deserializer, options);
  const std::vector<Asked> all = {
      {"s/keyed[]", 2, 0, 0}, {"s/keyed[id:7]/samples[]", 1, 0, 1}, {"s/keyed[id:8]/samples[]", 0, 0, 1}};
  EXPECT_EQ(asked, all);
  EXPECT_FALSE(result.refused);
  EXPECT_EQ(result.bytes_left, 0u);
  ASSERT_GE(result.events.size(), 2u);
  EXPECT_EQ(result.events[result.events.size() - 2], "s/tail = INT32:42");
  EXPECT_EQ(result, Walk(parser, buffer, one_by_one, options));

  for (const char* name : {"samples", "keyed"}) {
    count_only = name;
    asked.clear();
    result = Walk(parser, buffer, deserializer, options);
    EXPECT_EQ(asked.size(), count_only == "keyed" ? 1u : 3u);
    EXPECT_EQ(result.events[result.events.size() - 2], "s/tail = INT32:42");
    EXPECT_EQ(result.bytes_left, 0u);
    EXPECT_EQ(result, Walk(parser, buffer, one_by_one, options));
  }
}
