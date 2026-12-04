if(NOT EXISTS "${PURSUIT}")
  message(FATAL_ERROR "Native Pure Pursuit binary is missing")
endif()
execute_process(
  COMMAND "${PURSUIT}" 1 1 1
  INPUT_FILE "${TEST_INPUT}"
  OUTPUT_VARIABLE output
  ERROR_VARIABLE error
  RESULT_VARIABLE result
)
if(NOT result EQUAL 0)
  message(FATAL_ERROR "Pure Pursuit failed with ${result}: ${error}")
endif()
string(REPLACE "\r\n" "\n" output "${output}")
if(NOT output MATCHES "^0,1\n0\\.5404[0-9]+,1\n-0\\.5404[0-9]+,1\n0,-1\n$")
  message(FATAL_ERROR "Unexpected lookahead point or steering angle: ${output}")
endif()
