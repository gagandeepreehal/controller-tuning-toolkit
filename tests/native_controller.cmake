if(NOT EXISTS "${CONTROLLER}")
  message(FATAL_ERROR "Native controller binary is missing")
endif()

execute_process(
  COMMAND "${CONTROLLER}" 2 0.5 0.25
  INPUT_FILE "${TEST_INPUT}"
  OUTPUT_VARIABLE output
  ERROR_VARIABLE error
  RESULT_VARIABLE result
)
if(NOT result EQUAL 0)
  message(FATAL_ERROR "Native controller failed with ${result}: ${error}")
endif()
string(REPLACE "\r\n" "\n" output "${output}")
if(NOT output STREQUAL "5.5\n2.25\n0.25\n")
  message(FATAL_ERROR "PID lost proportional, integral or derivative state: ${output}")
endif()

execute_process(
  COMMAND "${CONTROLLER}" 2 0.5 0.25
  INPUT_FILE "${INVALID_INPUT}"
  OUTPUT_VARIABLE output
  ERROR_VARIABLE error
  RESULT_VARIABLE result
)
if(result EQUAL 0 OR NOT output STREQUAL "" OR NOT error MATCHES "timestep")
  message(FATAL_ERROR "Controller must reject a nonpositive timestep before writing output")
endif()
