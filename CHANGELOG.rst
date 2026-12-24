^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rosx_introspection
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.2.0 (2026-12-24)
------------------
* Faster parsing: 19 to 59 % less time per message in our benchmarks, with the same
  output. The parser compiles the schema once into a flat list of operations, and reads
  CDR values directly from the decoder; the ``FlatMessage`` and MessagePack writers avoid
  temporary copies (#54).
* The memory layout of ``Parser``, ``FlatMessageWriter`` and ``MsgpackMessageWriter``
  changed: code that uses the library must be recompiled.
* Discarded arrays whose values all have the same width are stepped over at once, instead
  of being read (#54).
* New overload of ``Parser::walkSchema()`` that takes ``WalkOptions``: the ``on_sequence``
  callback can ask for the number of elements of a sequence only
  (``SequenceAction::COUNT_ONLY``) (#54).
* New ``Parser::setByteSequenceBlobThreshold()``: byte sequences above a given size are
  passed whole to ``MessageWriter::writeBlob()``. Off by default (#52).
* The limit of ``max_array_size`` is now 65535; it was 10000 (#52).
* String values are read into a reused buffer, without an allocation per string (#51).
* Fix: a CDR message cut in the padding before a value was read past its end. It is now
  rejected with ``std::runtime_error`` (#53).
* Fix: any byte other than 0 is read as ``true``; loading a ``bool`` from a byte other
  than 0 and 1 was undefined behavior (#53).
* Fix: a sequence length above 2^31-1 is rejected (#52).
* Fix: a schema where the definition of a type is missing makes ``walkSchema()`` throw; it
  dereferenced a null pointer (#54).
* Fix: memory leak when a ``Variant`` that held a string was assigned a number (#54).
* ``package.xml`` declares the license of the project, MPL-2.0; it said MIT (#46).
* CI: remove Kilted, which is end of life.
* Contributors: Davide Faconti

3.1.3 (2026-11-03)
------------------
* Fix: IDL annotation arguments may contain quoted text with commas, parentheses and
  escaped quotes, character literals and comments, as rosidl writes ``@verbatim``
  annotations. Such schemas failed to parse (#48, PlotJuggler/PlotJuggler#851).
* Fix: a null or shorter-than-four-byte CDR buffer is rejected with
  ``std::runtime_error`` before the encapsulation header is read, instead of
  dereferencing a null pointer (#49, PlotJuggler/PlotJuggler#1315).
* Tests: the JSON tests are skipped when built with ``ROSX_HAS_JSON=OFF`` (#50).
* Contributors: Davide Faconti

3.1.2 (2026-09-12)
------------------
* Fix: a CDR sequence length was read as unsigned but stored in ``int32_t``; a length
  with the high bit set wrapped negative, bypassed the max-array guard, parsed the
  sequence as empty and let following fields be read from element bytes while
  ``deserialize()`` still reported success. The length is now unsigned and rejected
  when it exceeds the remaining bytes, at both walk sites (#47).
* Convert package share paths to strings for RoboStack/rolling (#45, Tobias Fischer).
* CI: add Lyrical to the matrix (#44).
* Contributors: Davide Faconti, Tobias Fischer

3.1.1 (2026-06-21)
------------------
* DDS ``@key`` members now contribute to the field path *in position*: the key
  value is rendered as a bracket immediately after the struct that owns it
  (e.g. ``topic[ArmID:0]/State``) instead of being appended at the end of the
  path. For a sequence of keyed structs the key replaces the numeric array
  index (e.g. ``Moves[J1]/...``, ``Moves[J2]/...``), so elements are identified
  by key rather than by unstable position.
* Fix key brackets accumulating across sequence elements (e.g.
  ``Moves[1]/...[J1][J2]``) by rolling them back per element.
* Key bracket formats: integral ``[field:value]``, enum ``[EnumName]``,
  string ``[value]``.
* Tests: added the IDLKeyConvergence suite asserting exact key paths.
* Contributors: Davide Faconti

3.1.0 (2026-05-30)
------------------
* Upstream DDS-correctness fixes that previously existed only in the
  PlotJuggler-vendored copy of this library:
* Bounded sequences: parse the ROS2 ``T[<=N]`` syntax as a length-prefixed
  sequence and expose the declared bound via ``ROSField::isUpperBound()`` /
  ``maxSize()``.
* DDS enum ``@value()`` compatibility: a ``@value(N)`` annotation sets the
  display value while the CDR wire value stays the sequential ordinal
  (``EnumValue::ddsCompatValue()``); enum name resolution now matches the wire
  ordinal.
* PL_CDR optional alignment: 4-byte align the optional member header relative to
  the CDR origin and bounds-check its size, fixing corruption of two or more
  consecutive unset optional members.
* Multiple ``@key`` fields now all contribute to the field path (the suffixes
  accumulate instead of overwriting), preventing path collisions between samples
  that differ only in an earlier key.
* Tests: added BoundedSequence, DDSEnumCompatValue, DDSEnumKeyValueAnnotation,
  TwoConsecutiveUnsetOptionals and MultipleKeyFields.
* Contributors: Davide Faconti

3.0.1 (2026-05-29)
------------------
* Fix a crash (out-of-bounds tree access) when deserializing a DDS union whose
  active case is a struct. The field tree models a union as a single leaf node,
  so walking the resolved case struct indexed a non-existent child node. The
  case struct is now walked safely to keep the CDR cursor aligned.
* Add regression test IDLDeserialize.UnionWithStructCase
* Contributors: Davide Faconti

3.0.0 (2026-05-26)
------------------
* Add IDL schema support and message-writer based deserialization
* Mark the breaking API update with a major version bump
* Contributors: Davide Faconti

2.3.0 (2026-04-06)
------------------
* Add Ubuntu CI workflow for non-ROS builds
* Use ament_cmake_gtest for tests in ROS2 builds
* Fix review issues: throw on bracket overflow, fix reserve, use num_brackets for estimate
* Split CI into per-distro workflows and add badges to README
* Add Rolling to CI matrix
* Add Kilted to CI matrix and bump checkout to v4
* Optimize toStr with precomputed path templates and segment table
* Make MCAP benchmark ROS-independent and add enable_testing()
* Contributors: Davide Faconti

2.2.1 (2026-04-06)
------------------
* Merge pull request `#39 <https://github.com/facontidavide/rosx_introspection//issues/39>`_ from gasmith/fix-test-deps
* cmake: Don't export test dependencies to downstream consumers
* Update variant.hpp
* Contributors: Davide Faconti, Greg Smith

2.1.0 (2026-02-21)
------------------
* Fix multiple bugs in serialization, deserialization, and JSON handling
  - Fix missing throw in ROS_Deserializer::deserialize for unsupported types
  - Fix NanoCDR_Deserializer::deserializeByteSequence crash on empty sequences
  - Fix ROS_Serializer buffer resize logic and UB (const-cast, type-punning)
  - Fix Tree::find using &_root instead of _root.get() on unique_ptr
  - Fix msgpack pointer invalidation after vector resize for large messages
  - Fix blob detection in deserialize() (was restricted to OTHER type only)
  - Fix deserializeIntoJson blob skip not advancing the deserializer
  - Fix serializeFromJson: add JSON parse error checking, type-safe value
  reading with range validation, proper null handling for missing fields
  - Add complete ROS_Serializer implementation (serialize, serializeString, etc.)
  - Add comprehensive test coverage for all fixes
  Co-Authored-By: Claude Opus 4.6 <noreply@anthropic.com>
* Merge pull request `#29 <https://github.com/facontidavide/rosx_introspection//issues/29>`_ from agxeed/fix/time-duration-nsec-serialization
  fix: correct nsecs duration serialization
* Merge pull request `#22 <https://github.com/facontidavide/rosx_introspection//issues/22>`_ from amarburg/bugfix_ament_export_testing_dependencies
  Add sensor_msgs, geometry_msgs as ament dependencies when BUILD_TESTING is true
* Merge pull request `#27 <https://github.com/facontidavide/rosx_introspection//issues/27>`_ from jorritolthuis/msgpack_cpp
  Make convertToMsgPack() available in C++
* Merge pull request `#30 <https://github.com/facontidavide/rosx_introspection//issues/30>`_ from agxeed/fix/compiler-warnings
  fix: compiler warnings
* Merge pull request `#32 <https://github.com/facontidavide/rosx_introspection//issues/32>`_ from konsim83/feature/replace_rosbag2_cpp_with_rclcpp
  Use rclcpp type support instead of rosbag2_cpp
* fix: compiler warnings
* fix: correct nsecs duration serialization
* Make convertToMsgPack() available in C++
* Add sensor_msgs, geometry_msgs as ament dependencies when BUILD_TESTING
* remove ament_target_dependencies
* Contributors: Davide Faconti, Jorrit Olthuis, Konrad Simon, Rein Appeldoorn, admin

2.0.1 (2025-10-01)
------------------
* Merge pull request `#21 <https://github.com/facontidavide/rosx_introspection/issues/21>`_ from bryzhao/fix/scikit-build-core-compatibility
  Fix CMakeLists to support scikit-build-core installations
* Fix CMakeLists to support scikit-build-core installations
* Merge pull request `#20 <https://github.com/facontidavide/rosx_introspection/issues/20>`_ from nealtanner/bugfix/mac-compliation
  fix compilation errors on mac
* replace sprintf with snprintf
* inline vs constexpr
* Contributors: Bryan Zhao, Davide Faconti, Neal Tanner

2.0.0 (2025-09-24)
------------------
* optionally remove JSON support
* new formatting
* fix memory and add README
* add python binding
* NanoCDR
* Merge pull request `#16 <https://github.com/facontidavide/rosx_introspection/issues/16>`_ from traversaro/patch-1
  Add missing include of functional header in message_definition_cache.cpp
* Fix issue `#13 <https://github.com/facontidavide/rosx_introspection/issues/13>`_
* Merge pull request `#11 <https://github.com/facontidavide/rosx_introspection/issues/11>`_ from valgur/bugfix/clang
  Fix ros_parser.cpp compilation failures on Clang
* Contributors: Davide Faconti, Martin Valgur, Silvio Traversaro

1.0.2 (2024-07-28)
------------------
* bug fix
* add unit tests
* Contributors: Davide Faconti

1.0.1 (2024-06-29)
------------------
* use CPM to download dependenies
* Merge pull request `#9 <https://github.com/facontidavide/rosx_introspection/issues/9>`_ from valgur/feature/cmake-improvements
* Contributors: Davide Faconti, Martin Valgur

1.0.0 (2024-06-26)
------------------
* New version including JSON conversion
* Contributors: Basavaraj-PN, Davide Faconti, ahmad-ra
