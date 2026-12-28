#pragma once
enum { M1_BENCH_BASE=3, M1_BENCH_TRACK=4, M1_LINE_TRIM=5, FORWARD_RUN=6 };
float PID_Step(unsigned i,float target,float rpm,int moving,int profile,float dt);
float PID_StepBalanced(unsigned i,float target,float rpm,int moving,int profile,float dt,float side_weight);
