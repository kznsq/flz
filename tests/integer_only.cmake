# Fails unless every source of the library and of its archives computes in
# whole numbers only: outside its comments and strings it names no
# floating-point type, writes no floating-point number and names no function
# of <cmath>. So no choice of the encoder, and no byte of its output, can
# depend on how a machine or a compiler rounds.
#   cmake -DSOURCE=<the directory of CMakeLists.txt> -P integer_only.cmake
file(GLOB files "${SOURCE}/src/*.hpp" "${SOURCE}/src/*.cpp" "${SOURCE}/include/flz/*.hpp"
     "${SOURCE}/tools/archive.*" "${SOURCE}/tools/float_twins.hpp")
# progress.hpp and the library's header tell the caller a fraction and get
# nothing back; word_primer.hpp is a text for the models, quoted. The command
# line tool, not looked at, prints ratios and times.
list(FILTER files EXCLUDE REGEX "/src/(progress|word_primer)\\.hpp$|/include/flz/flz\\.hpp$")
list(LENGTH files count)
if(count LESS 50)
  message(FATAL_ERROR "only ${count} sources found under ${SOURCE}")
endif()
# Types and headers, those of vectors too, and what gives or takes such numbers unnamed.
set(types "float|double|(float|double)_t|(std::)?b?float[0-9]+_t|_Float[0-9]+x?|__float[0-9]+|__fp16|__bf16"
          "|float[0-9]+x[0-9]+(x[0-9]+)?_t|v[a-z0-9_]*_f(16|32|64)(_[a-z0-9_]*)?|__m(128|256|512)[dh]?|_mm[0-9]*_[a-z0-9_]*[ps][sdh]"
          "|cmath|math\\.h|complex|difftime|load_factor|max_load_factor"
          "|(uniform_real|normal|lognormal|exponential|gamma|weibull|cauchy|bernoulli|binomial|poisson|discrete)_distribution"
          "|generate_canonical")
string(CONCAT types ${types})
# Functions, with the endings of float and long double; a word of its own may
# have such a name (`round`), so these count when called or named within std.
set(functions "(log|log2|log10|log1p|logb|exp|exp2|expm1|pow|sqrt|cbrt|hypot|ceil|floor|l?l?round|trunc|l?l?rint"
              "|nearbyint|fabs|fmod|fma|fdim|modf|remainder|remquo|ldexp|frexp|scalbl?n|ilogb|nextafter|lerp|erfc?|[tl]gamma"
              "|a?(sin|cos|tan)h?|atan2)[fl]?|sto(f|d|ld)|strto(f|d|ld)|atof")
string(CONCAT functions ${functions})
foreach(file IN LISTS files)
  file(READ "${file}" text)
  # Strings, characters and comments out, whichever begins first.
  string(REGEX REPLACE "\"([^\"\\\n]|\\\\.)*\"|'([^'\\\n]|\\\\.)'|//[^\n]*|/\\*([^*]|\\*+[^*/])*\\*+/" " " code "${text}")
  string(REGEX REPLACE "[ \t\r\n]+" " " code " ${code} ")
  string(REPLACE "->" "." code "${code}")
  string(REPLACE " :: " "::" code "${code}")
  if(code MATCHES "[^A-Za-z0-9_.](__builtin_)?(${functions}) ?\\(" OR code MATCHES "(std::|__builtin_)(${functions})[^A-Za-z0-9_]")
    message(FATAL_ERROR "${file} calls ${CMAKE_MATCH_0}: floating point")
  endif()
  if(code MATCHES "[^A-Za-z0-9_](${types})[^A-Za-z0-9_]")
    message(FATAL_ERROR "${file} names ${CMAKE_MATCH_1}: floating point")
  endif()
  if(code MATCHES "std::numbers|< ?numbers ?>")
    message(FATAL_ERROR "${file} uses the constants of <numbers>: floating point")
  endif()
  # A number with a point or an exponent; a hexadecimal one with a point or
  # a binary exponent.
  if(code MATCHES "[^A-Za-z0-9_.'](\\.[0-9][0-9A-Za-z_.']*)")
    message(FATAL_ERROR "${file} writes the floating-point number ${CMAKE_MATCH_1}")
  endif()
  string(REGEX REPLACE "[^A-Za-z0-9_.']+" " " code "${code}")
  string(REGEX MATCHALL " [0-9][0-9A-Za-z_.']*" numbers "${code}")
  foreach(number IN LISTS numbers)
    string(STRIP "${number}" number)
    if(number MATCHES "^0[xX]")
      if(number MATCHES "[.pP]")
        message(FATAL_ERROR "${file} writes the floating-point number ${number}")
      endif()
    elseif(number MATCHES "[.eE]")
      message(FATAL_ERROR "${file} writes the floating-point number ${number}")
    endif()
  endforeach()
endforeach()
