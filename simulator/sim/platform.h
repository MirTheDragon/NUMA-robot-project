#pragma once
#include <map>
#include <string>
struct ServoBoard { unsigned freq = 0; unsigned counts[16] = {}; };
void simSend(const std::string& json);
void simControlTick(const std::map<int, ServoBoard>& boards);  // implemented in telemetry.cpp
void simRobotMoved();  // a foot or the body was told to go somewhere else; the test route waits for this to stop
