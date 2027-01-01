d2k_add_unit_test(matrix_test
  SOURCES matrix_test.cxx transform_test.cxx vector_test.cxx
  DEPENDS tmatrix)
d2k_add_unit_test(svd_test SOURCES svd_test.cxx DEPENDS tmatrix)
d2k_add_unit_test(ddmisc_test
  SOURCES containers_test.cxx log_test.cxx random_test.cxx
  DEPENDS ddmisc Threads::Threads)
d2k_add_unit_test(param_parser_test SOURCES param_parser_test.cxx DEPENDS ddmisc)
