/**
 * Ferrum KM API Protocol Definitions
 * 
 * Text-based protocol: km.command(arg1, arg2, ...)\n
 * Response: >>> after each command
 */

#ifndef FERRUM_PROTOCOL_H
#define FERRUM_PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>

// Protocol constants
#define FERRUM_MAX_LINE 256
#define FERRUM_RESPONSE ">>>\r\n"
#define FERRUM_RESPONSE_LEN 5

// Command prefixes
#define FERRUM_PREFIX "km."
#define FERRUM_PREFIX_LEN 3

// Command names, syntax and argument validation live in the shared
// ferrum-parser library (lib/ferrum-parser, ferrum_parse.h).

#endif // FERRUM_PROTOCOL_H
