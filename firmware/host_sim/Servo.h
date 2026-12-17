#pragma once
struct Servo{ int us=1500; int deg=0; void attach(int){} void writeMicroseconds(int u){us=u;} void write(int d){deg=d;} };
