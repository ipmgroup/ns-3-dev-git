build_lib(
  LIBNAME lr20xx
  SOURCE_FILES
    model/lr20xx-channel.cc
    model/lr20xx-phy-mode.cc
    model/lr20xx-phy.cc
    model/lr20xx-rician-fading.cc
  HEADER_FILES
    model/lr20xx-channel.h
    model/lr20xx-phy-mode.h
    model/lr20xx-phy.h
    model/lr20xx-rician-fading.h
  LIBRARIES_TO_LINK
    ${libpropagation}
  TEST_SOURCES
    test/lr20xx-test-suite.cc
)
