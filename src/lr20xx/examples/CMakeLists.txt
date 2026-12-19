build_lib_example(
  NAME lr20xx-range-example
  SOURCE_FILES lr20xx-range-example.cc
  LIBRARIES_TO_LINK
    ${liblr20xx}
)

build_lib_example(
  NAME horizon-link
  SOURCE_FILES horizon-link.cc
  LIBRARIES_TO_LINK
    ${liblr20xx}
    ${libpropagation}
    ${libmobility}
    ${libcore}
)

build_lib_example(
  NAME mlrs-link
  SOURCE_FILES mlrs-link.cc
  LIBRARIES_TO_LINK
    ${liblr20xx}
    ${libpropagation}
    ${libmobility}
    ${libcore}
)
