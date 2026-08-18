#include "tests/approach_solver_tests.h"
#include "tests/fanet_tests.h"
#include "tests/gps_tests.h"

#include <Arduino.h>
#include "etl/message_bus.h"

void run_tests(etl::imessage_bus* bus) {
  test_gps_parsing(bus);
  test_fanet_neighbors_empty_distance(bus);
  test_approach_solver();
  while (true) {
    Serial.println("All tests were successful.");
    delay(5000);
  }
}
