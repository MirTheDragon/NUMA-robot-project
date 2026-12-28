#pragma once
struct libevdev { int unused; };
inline int libevdev_new_from_fd(int, libevdev** d) { static libevdev x; *d = &x; return 0; }
inline const char* libevdev_get_name(const libevdev*) { return "8BitDo (simulated)"; }
inline void libevdev_free(libevdev*) {}
