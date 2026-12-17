# Architecture

The protocol carries SI units: radians, metres, seconds, newtons, and
newton-metres. Control policies own limits and fault handling; backends only
translate commands and samples. A hardware deployment must supply a transport
to `URRobotBackend`, making the real connection explicit and testable.
The Kunwei wrench reader is a second device on its own TCP socket. It does
not replace that transport, and its samples stay in device units until a
real force loop converts them.
