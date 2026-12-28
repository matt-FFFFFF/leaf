#include "comms/fanet_radio.h"

// Kept apart from the radio code so that the simulator, which replaces that code, can test it.
String FanetAddressToString(FANET::Address address) {
  char buffer[7];
  snprintf(buffer, sizeof(buffer), "%06lX", static_cast<unsigned long>(address.asUint()));
  return String(buffer);
}
