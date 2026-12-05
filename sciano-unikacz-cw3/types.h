#pragma once

enum MeasState { M_OK, M_HELD, M_FAR };

struct Trapezoid { float a, b, c, d; };

enum Phase { IDLE, COUNTDOWN, DRIVE, REFERENCE, BRAKING, STOPPED };
