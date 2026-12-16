# Fails unless every file named in FILES (separated by "|") computes in whole
# numbers only: outside its comments it names no floating-point type, writes
# no floating-point number and calls no function of <cmath>.
#   cmake -DFILES=<file>|<file> -P integer_only.cmake
string(REPLACE "|" ";" files "${FILES}")
set(words float double cmath math.h log log2 log10 exp exp2 pow sqrt cbrt hypot ceil floor round lround llround trunc
          rint lrint nearbyint fabs fmod remainder ldexp frexp scalbn sin cos tan asin acos atan atan2 sinh cosh tanh)
foreach(file IN LISTS files)
  file(READ "${file}" text)
  # Comments out; then everything that is not part of a name or a number
  # becomes a space, so that the words stand apart.
  string(REGEX REPLACE "//[^\n]*" "" code "${text}")
  string(REGEX REPLACE "[^A-Za-z0-9_.'\n]" " " code "${code}")
  string(REGEX REPLACE "\n" " " code "${code}")
  foreach(word IN LISTS words)
    string(REPLACE "." "\\." pattern "${word}")
    if(code MATCHES "(^| )${pattern}( |$)")
      message(FATAL_ERROR "${file} names ${word}: floating point")
    endif()
  endforeach()
  # A number with a point or an exponent; a hexadecimal one with a point or
  # a binary exponent.
  if(code MATCHES "(^| )(\\.[0-9][0-9A-Za-z_.']*)")
    message(FATAL_ERROR "${file} writes the floating-point number ${CMAKE_MATCH_2}")
  endif()
  string(REGEX MATCHALL "(^| )[0-9][0-9A-Za-z_.']*" numbers "${code}")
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
