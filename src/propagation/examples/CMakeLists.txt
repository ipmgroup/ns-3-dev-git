build_lib_example(
  NAME main-propagation-loss
  SOURCE_FILES main-propagation-loss.cc
  LIBRARIES_TO_LINK
    ${libcore}
    ${libpropagation}
    ${libconfig-store}
    ${libstats}
    ${libmobility}
    ${libbuildings}
)

build_lib_example(
  NAME jakes-propagation-model-example
  SOURCE_FILES jakes-propagation-model-example.cc
  LIBRARIES_TO_LINK
    ${libcore}
    ${libpropagation}
    ${libbuildings}
)

build_lib_example(
  NAME smooth-earth-propagation-loss-example
  SOURCE_FILES smooth-earth-propagation-loss-example.cc
  LIBRARIES_TO_LINK
    ${libcore}
    ${libpropagation}
    ${libmobility}
)
