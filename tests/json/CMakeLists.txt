d2k_add_unit_test(json_test
  SOURCES
    json_examples_test.cxx
    json_hjson_test.cxx
    json_include_test.cxx
    json_parser_test.cxx
    json_random_test.cxx
    json_reader_test.cxx
    json_value_test.cxx
    json_writer_test.cxx
  DEPENDS d2kjson)
target_compile_definitions(json_test PRIVATE
  D2K_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
