#include <unistd.h>
#include <iostream>
#include <atomic>
#include <signal.h>
#include "moteus.h"

std::atomic<bool> g_shutdown_requested = false;

std::shared_ptr<mjbots::moteus::Controller> g_motor;

void HandleSigint(int) {
  g_shutdown_requested = true;
}

// Returns the current time in seconds
static double GetNow() {
    struct timespec ts = {};
    ::clock_gettime(CLOCK_MONOTONIC_RAW, &ts);
    return static_cast<double>(ts.tv_sec) +
        static_cast<double>(ts.tv_nsec) / 1e9;
}

int main(int argc, char** argv) {
  using namespace mjbots;

  moteus::Controller::DefaultArgProcess(argc, argv);

  moteus::Controller::Options options;
  int servo_id = 1;


  options.id = servo_id;
  options.position_format.accel_limit = moteus::kFloat;

  auto controller = std::make_shared<moteus::Controller>(options);
  g_motor = controller;
  signal(SIGINT, HandleSigint);

  // Clear any existing faults
  controller->SetStop();


  double contract_amount = -3.3;
  double extend_amount = -4.8;


  moteus::PositionMode::Command contract_cmd;
  contract_cmd.position = contract_amount;
  contract_cmd.velocity = 0;
  contract_cmd.kp_scale = 0.0;
  contract_cmd.kd_scale = 0.0;
  contract_cmd.ilimit_scale = 0.0;
  contract_cmd.feedforward_torque = 1; 

 

  moteus::PositionMode::Command extend_cmd;
  extend_cmd.position = extend_amount;
  extend_cmd.velocity = 0;
  extend_cmd.kp_scale = 0.0;
  extend_cmd.kd_scale = 0.0;
  extend_cmd.ilimit_scale = 0.0;
  extend_cmd.feedforward_torque = 1; 

  moteus::PositionMode::Command hold_extend;
  hold_extend.position = extend_amount;
  hold_extend.velocity = 0.0;
  hold_extend.accel_limit = 30;
  hold_extend.velocity_limit = 30;

  moteus::PositionMode::Command hold_contract;
  hold_contract.position = contract_amount;
  hold_contract.velocity = 0.0;
  hold_contract.accel_limit = 30;
  hold_contract.velocity_limit = 30;



  // Timers
  const double extend_duration = 0.2;
  const double hold_extend_duration = 0.2;      
  const double contract_duration = 0.5;
  const double hold_contract_duration = 2;       

  double start_extend = GetNow();
  double start_hold = start_extend + extend_duration;
  double start_contract = start_hold + hold_extend_duration;
  double start_hold_contract = start_contract + contract_duration;

  while (!g_shutdown_requested) {
    double now = GetNow();
    if (now - start_extend <= extend_duration) {
      // Leg extension
      controller->SetPosition(extend_cmd);
    }
    else if (now - start_hold <= hold_extend_duration) {
      // Hold extension
      controller->SetPosition(hold_extend);
    }
    else if(now - start_contract <= contract_duration){
      // Leg contraction
      controller->SetPosition(contract_cmd);
    }
    else if (now - start_hold_contract <= hold_contract_duration) {
      // Hold contraction
      controller->SetPosition(hold_contract);
    }
    else{
      controller->SetStop();
      start_extend = GetNow();
      start_hold = start_extend + extend_duration;
      start_contract = start_hold + hold_extend_duration;
      start_hold_contract = start_contract + contract_duration;
    }



    std::string status_line;
    char buf[4096] = {};


    ::printf("%s  \r", status_line.c_str());
    ::fflush(::stdout);
    
    ::usleep(20000); 
  }

  if (g_motor) g_motor->SetStop();

  return 0;
}


