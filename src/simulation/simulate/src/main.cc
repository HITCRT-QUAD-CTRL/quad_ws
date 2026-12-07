#include <mujoco/mujoco.h>

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <memory>
#include <mutex>
#include <new>
#include <string>
#include <thread>

#include "array_safety.h"
#include "glfw_adapter.h"
#include "rclcpp/rclcpp.hpp"
#include "simulate.h"
#include "simulate/simulate_node.h"

#define MUJOCO_PLUGIN_DIR "mujoco_plugin"

extern "C" {
#include <sys/errno.h>
#include <unistd.h>
}

namespace {
namespace mj = ::mujoco;
namespace mju = ::mujoco::sample_util;

// constants
const double syncMisalign =
    0.1;  // maximum mis-alignment before re-sync (simulation seconds)
const double simRefreshFraction =
    0.7;                        // fraction of refresh available for simulation
const int kErrorLength = 1024;  // load error string length

// model and data
mjModel* m = nullptr;
mjData* d = nullptr;

// control noise variables
mjtNum* ctrlnoise = nullptr;

std::shared_ptr<SimulateNode> sim_node_ptr;
double default_qpos[12];
std::string g_start_keyframe;
double global_ctrl[12];

bool g_start_paused = false;

using Seconds = std::chrono::duration<double>;

//---------------------------------------- plugin handling
//-----------------------------------------

// return the path to the directory containing the current executable
// used to determine the location of auto-loaded plugin libraries
std::string getExecutableDir() {
  constexpr char kPathSep = '/';
  const char* path = "/proc/self/exe";
  std::string realpath = [&]() -> std::string {
    std::unique_ptr<char[]> realpath(nullptr);
    std::uint32_t buf_size = 128;
    bool success = false;
    while (!success) {
      realpath.reset(new (std::nothrow) char[buf_size]);
      if (!realpath) {
        std::cerr << "cannot allocate memory to store executable path\n";
        return "";
      }

      std::size_t written = readlink(path, realpath.get(), buf_size);
      if (written < buf_size) {
        realpath.get()[written] = '\0';
        success = true;
      } else if (written == -1) {
        if (errno == EINVAL) {
          // path is already not a symlink, just use it
          return path;
        }

        std::cerr << "error while resolving executable path: "
                  << strerror(errno) << '\n';
        return "";
      } else {
        // realpath is too small, grow and retry
        buf_size *= 2;
      }
    }
    return realpath.get();
  }();

  if (realpath.empty()) {
    return "";
  }

  for (std::size_t i = realpath.size() - 1; i > 0; --i) {
    if (realpath.c_str()[i] == kPathSep) {
      return realpath.substr(0, i);
    }
  }

  // don't scan through the entire file system's root
  return "";
}

// scan for libraries in the plugin directory to load additional plugins
void scanPluginLibraries() {
  // check and print plugins that are linked directly into the executable
  int nplugin = mjp_pluginCount();
  if (nplugin) {
    std::printf("Built-in plugins:\n");
    for (int i = 0; i < nplugin; ++i) {
      std::printf("    %s\n", mjp_getPluginAtSlot(i)->name);
    }
  }

  const std::string sep = "/";

  const std::string executable_dir = getExecutableDir();
  if (executable_dir.empty()) {
    return;
  }

  const std::string plugin_dir = getExecutableDir() + sep + MUJOCO_PLUGIN_DIR;
  mj_loadAllPluginLibraries(
      plugin_dir.c_str(), +[](const char* filename, int first, int count) {
        std::printf("Plugins registered by library '%s':\n", filename);
        for (int i = first; i < first + count; ++i) {
          std::printf("    %s\n", mjp_getPluginAtSlot(i)->name);
        }
      });
}

//------------------------------------------- simulation
//-------------------------------------------

mjModel* LoadModel(const char* file, mj::Simulate& sim) {
  // this copy is needed so that the mju::strlen call below compiles
  char filename[mj::Simulate::kMaxFilenameLength];
  mju::strcpy_arr(filename, file);

  // make sure filename is not empty
  if (!filename[0]) {
    return nullptr;
  }

  // load and compile
  char loadError[kErrorLength] = "";
  mjModel* mnew = 0;
  if (mju::strlen_arr(filename) > 4 &&
      !std::strncmp(
          filename + mju::strlen_arr(filename) - 4, ".mjb",
          mju::sizeof_arr(filename) - mju::strlen_arr(filename) + 4)) {
    mnew = mj_loadModel(filename, nullptr);
    if (!mnew) {
      mju::strcpy_arr(loadError, "could not load binary model");
    }
  } else {
    mnew = mj_loadXML(filename, nullptr, loadError, kErrorLength);
    // remove trailing newline character from loadError
    if (loadError[0]) {
      int error_length = mju::strlen_arr(loadError);
      if (loadError[error_length - 1] == '\n') {
        loadError[error_length - 1] = '\0';
      }
    }
  }

  mju::strcpy_arr(sim.load_error, loadError);

  if (!mnew) {
    std::printf("%s\n", loadError);
    return nullptr;
  }

  // compiler warning: print and pause
  if (loadError[0]) {
    // mj_forward() below will print the warning message
    std::printf("Model compiled, but simulation warning (paused):\n  %s\n",
                loadError);
    sim.run = 0;
  }

  return mnew;
}

void ApplyStartState(mjModel* m, mjData* d) {
  if (!m || !d) return;

  int kid = -1;
  if (!g_start_keyframe.empty()) {
    kid = mj_name2id(m, mjOBJ_KEY, g_start_keyframe.c_str());
  }

  if (kid >= 0) {
    // key_qpos 是 nkey x nq 的扁平数组
    mju_copy(d->qpos, m->key_qpos + kid * m->nq, m->nq);
    if (m->key_ctrl) {
      mju_copy(d->ctrl, m->key_ctrl + kid * m->nu, m->nu);
    }
    mj_forward(m, d);
    RCLCPP_INFO(sim_node_ptr->get_logger(),
                "start from keyframe '%s': base z = %.4f",
                g_start_keyframe.c_str(), d->qpos[2]);
  } else {
    if (!g_start_keyframe.empty()) {
      RCLCPP_WARN(sim_node_ptr->get_logger(),
                  "keyframe '%s' not found, fallback to qpos params",
                  g_start_keyframe.c_str());
    }
    for (int i = 0; i < 12; ++i) {
      d->qpos[7 + i] = default_qpos[i];
    }
    mj_forward(m, d);
    RCLCPP_INFO(sim_node_ptr->get_logger(),
                "start from qpos params: base z = %.4f", d->qpos[2]);
  }
}

// simulate in background thread (while rendering in main thread)
void PhysicsLoop(mj::Simulate& sim) {
  // cpu-sim syncronization point
  std::chrono::time_point<mj::Simulate::Clock> syncCPU;
  mjtNum syncSim = 0;

  // run until asked to exit
  while (!sim.exitrequest.load()) {
    if (sim.uiloadrequest.load()) {
      sim.uiloadrequest.fetch_sub(1);
      sim.LoadMessage(sim.filename);
      mjModel* mnew = LoadModel(sim.filename, sim);
      mjData* dnew = nullptr;
      if (mnew) dnew = mj_makeData(mnew);
      if (dnew) {
        sim.Load(mnew, dnew, sim.filename);

        // lock the sim mutex
        const std::unique_lock<std::recursive_mutex> lock(sim.mtx);

        mj_deleteData(d);
        mj_deleteModel(m);

        m = mnew;
        d = dnew;
        ApplyStartState(m, d);
        sim_node_ptr->set_model(m, d);

        // allocate ctrlnoise
        free(ctrlnoise);
        ctrlnoise = static_cast<mjtNum*>(malloc(sizeof(mjtNum) * m->nu));
        mju_zero(ctrlnoise, m->nu);
      } else {
        sim.LoadMessageClear();
      }
    }

    // sleep for 1 ms or yield, to let main thread run
    //  yield results in busy wait - which has better timing but kills battery
    //  life
    if (sim.run && sim.busywait) {
      std::this_thread::yield();
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    {
      // lock the sim mutex
      const std::unique_lock<std::recursive_mutex> lock(sim.mtx);

      // run only if model is present
      if (m) {
        // running
        if (sim.run) {
          bool stepped = false;

          // record cpu time at start of iteration
          const auto startCPU = mj::Simulate::Clock::now();

          // elapsed CPU and simulation time since last sync
          const auto elapsedCPU = startCPU - syncCPU;
          double elapsedSim = d->time - syncSim;

          // inject noise
          if (sim.ctrl_noise_std) {
            // convert rate and scale to discrete time (Ornstein–Uhlenbeck)
            mjtNum rate = mju_exp(-m->opt.timestep /
                                  mju_max(sim.ctrl_noise_rate, mjMINVAL));
            mjtNum scale = sim.ctrl_noise_std * mju_sqrt(1 - rate * rate);

            for (int i = 0; i < m->nu; i++) {
              // update noise
              ctrlnoise[i] =
                  rate * ctrlnoise[i] + scale * mju_standardNormal(nullptr);

              // apply noise
              d->ctrl[i] = ctrlnoise[i];
            }
          }

          // requested slow-down factor
          double slowdown = 100 / sim.percentRealTime[sim.real_time_index];

          // misalignment condition: distance from target sim time is bigger
          // than syncmisalign
          bool misaligned = mju_abs(Seconds(elapsedCPU).count() / slowdown -
                                    elapsedSim) > syncMisalign;

          // out-of-sync (for any reason): reset sync times, step
          if (elapsedSim < 0 || elapsedCPU.count() < 0 ||
              syncCPU.time_since_epoch().count() == 0 || misaligned ||
              sim.speed_changed) {
            // re-sync
            syncCPU = startCPU;
            syncSim = d->time;
            sim.speed_changed = false;

            // run single step, let next iteration deal with timing
            mj_step(m, d);
            stepped = true;
          }

          // in-sync: step until ahead of cpu
          else {
            bool measured = false;
            mjtNum prevSim = d->time;

            double refreshTime = simRefreshFraction / sim.refresh_rate;

            // step while sim lags behind cpu and within refreshTime
            while (Seconds((d->time - syncSim) * slowdown) <
                       mj::Simulate::Clock::now() - syncCPU &&
                   mj::Simulate::Clock::now() - startCPU <
                       Seconds(refreshTime)) {
              // measure slowdown before first step
              if (!measured && elapsedSim) {
                sim.measured_slowdown =
                    std::chrono::duration<double>(elapsedCPU).count() /
                    elapsedSim;
                measured = true;
              }

              // call mj_step
              mj_step(m, d);
              stepped = true;

              // break if reset
              if (d->time < prevSim) {
                break;
              }
            }
          }

          // save current state to history buffer
          if (stepped) {
            sim.AddToHistory();
          }
        }

        // paused
        else {
          // run mj_forward, to update rendering and joint sliders
          mj_forward(m, d);
          sim.speed_changed = true;
        }
      }
    }  // release std::lock_guard<std::mutex>
  }
}
}  // namespace

//-------------------------------------- physics_thread
//--------------------------------------------

void PhysicsThread(mj::Simulate* sim, const char* filename) {
  // request loadmodel if file given (otherwise drag-and-drop)
  if (filename != nullptr) {
    sim->LoadMessage(filename);
    m = LoadModel(filename, *sim);
    if (m) {
      // lock the sim mutex
      const std::unique_lock<std::recursive_mutex> lock(sim->mtx);

      d = mj_makeData(m);
    }
    if (d) {
      sim->Load(m, d, filename);

      // lock the sim mutex
      const std::unique_lock<std::recursive_mutex> lock(sim->mtx);

      ApplyStartState(m, d);

      if (g_start_paused) {
        sim->run = 0;
        RCLCPP_INFO(sim_node_ptr->get_logger(),
                    "simulation starts paused (press space to run)");
      }

      // allocate ctrlnoise
      free(ctrlnoise);
      ctrlnoise = static_cast<mjtNum*>(malloc(sizeof(mjtNum) * m->nu));
      mju_zero(ctrlnoise, m->nu);
    } else {
      sim->LoadMessageClear();
    }
  }

  PhysicsLoop(*sim);

  // delete everything we allocated
  free(ctrlnoise);
  mj_deleteData(d);
  mj_deleteModel(m);
}

void MyController(const mjModel* m, mjData* d) {
  std::lock_guard<std::mutex> lk(sim_node_ptr->set_torque_mutex);

  const double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - sim_node_ptr->last_torque_time_).count();

  if (age > sim_node_ptr->command_timeout_) {
    for (int i = 0; i < m->nu; ++i) d->ctrl[i] = 0.0;
    RCLCPP_WARN_THROTTLE(sim_node_ptr->get_logger(),
                         *sim_node_ptr->get_clock(), 2000,
                         "torque timeout (%.0f ms), ctrl=0",
                         sim_node_ptr->command_timeout_ * 1000.0);
    return;
  }

  for (int i = 0; i < 12; ++i) {
    const int a = sim_node_ptr->jnt_act_id_[i];
    if (a >= 0 && a < m->nu) {
      d->ctrl[a] = sim_node_ptr->torque_msg_.joint_torques[i] +
                   sim_node_ptr->wbc_torque_msg_.joint_torques[i];
    }
  }
}

// run event loop
int main(int argc, char** argv) {
  // print version, check compatibility
  rclcpp::init(argc, argv);
  sim_node_ptr = std::make_shared<SimulateNode>();

  RCLCPP_INFO(sim_node_ptr->get_logger(), "MuJoCo version %s\n",
              mj_versionString());
  if (mjVERSION_HEADER != mj_version()) {
    RCLCPP_ERROR(sim_node_ptr->get_logger(), "MuJoCo version %s\n",
                 mj_versionString());
  }

  // scan for libraries in the plugin directory to load additional plugins
  scanPluginLibraries();

  mjvCamera cam;
  mjv_defaultCamera(&cam);

  mjvOption opt;
  mjv_defaultOption(&opt);

  mjvPerturb pert;
  mjv_defaultPerturb(&pert);

  // simulate object encapsulates the UI
  sim_node_ptr->declare_parameter("is_gpu_accelerated", rclcpp::PARAMETER_BOOL);
  //声明一个bool param
  sim_node_ptr->declare_parameter("is_use_cheat_mode",rclcpp::PARAMETER_BOOL);

  sim_node_ptr->declare_parameter("command_timeout", 0.2);
  sim_node_ptr->declare_parameter("start_keyframe", "lying");
  sim_node_ptr->declare_parameter("start_paused", false);

  sim_node_ptr->command_timeout_ =
    sim_node_ptr->get_parameter("command_timeout").as_double();
  g_start_keyframe =
    sim_node_ptr->get_parameter("start_keyframe").as_string();
  g_start_paused = sim_node_ptr->get_parameter("start_paused").as_bool();

  auto sim = std::make_unique<mj::Simulate>(
      std::make_unique<mj::GlfwAdapter>(), &cam, &opt, &pert,
      /* is_passive = */ false,
      /* is_gpu_accelerated = */
      sim_node_ptr->get_parameter("is_gpu_accelerated").as_bool());
  //读取
  sim_node_ptr->is_use_cheat_mode =
      sim_node_ptr->get_parameter("is_use_cheat_mode").as_bool();
  
  // if (sim_node_ptr->is_use_cheat_mode)
  // {

  //   sim_node_ptr->imu_timer_->cancel();
  //   sim_node_ptr->encoder_timer_->cancel();
  // }
  // else
  // {
  // sim_node_ptr->state_timer_->cancel();
  // }

  sim_node_ptr->declare_parameter("model_name", rclcpp::PARAMETER_STRING);
  sim_node_ptr->declare_parameter("scene_name", "scene");
  std::map<std::string, double> qpos_params = {
      {"qpos0", 0}, {"qpos1", 0}, {"qpos2", 0},  {"qpos3", 0},
      {"qpos4", 0}, {"qpos5", 0}, {"qpos6", 0},  {"qpos7", 0},
      {"qpos8", 0}, {"qpos9", 0}, {"qpos10", 0}, {"qpos11", 0},
  };
  sim_node_ptr->declare_parameters("", qpos_params);
  for (int i = 0; i < 12; ++i) {
    std::string qpos_name = "qpos" + std::to_string(i);
    default_qpos[i] = sim_node_ptr->get_parameter(qpos_name).as_double();
  }

  const char* filename = nullptr;
#ifdef MODELS_PATH
  std::string models_path(MODELS_PATH);
  std::string model_name =
      sim_node_ptr->get_parameter("model_name").as_string();
  std::string scene_name =
      sim_node_ptr->get_parameter("scene_name").as_string();
  std::string file_name_str = models_path + model_name + "/" + scene_name + ".xml";
  filename = file_name_str.c_str();
#endif

  std::thread physicsthreadhandle(&PhysicsThread, sim.get(), filename);

  while (!sim_node_ptr->is_ready()) {
    if (d) {
      sim_node_ptr->set_model(m, d);
      sim_node_ptr->set_mutex(&(sim->mtx));
      sim_node_ptr->set_ctrl_ptr(global_ctrl);
    }
    std::this_thread::sleep_for(5ms);
  }
  std::thread execthreadhandle([&]() { rclcpp::spin(sim_node_ptr); });
  mjcb_control = MyController;

  // start simulation UI loop (blocking call)
  sim->RenderLoop();
  rclcpp::shutdown();
  physicsthreadhandle.join();
  execthreadhandle.join();

  return 0;
}
