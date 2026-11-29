#include "StellariumSimulation.h"
#include "Body.h"
#include "Integrators.h"
#include "Joint.h"
#include "SpatialInertia.h"
#include "Vector.h"
#include "Vector3.h"

#include <mutex>
#include <string>
#include <thread>
#include <memory>
#include <cassert>
#include <chrono>


namespace Stellarium
{

StellariumSimulation::StellariumSimulation() {
    _multibody = std::make_unique<Multibody>([this](){ return this->getConstantGravity(); });
}

void StellariumSimulation::addGraphics()
{
#ifdef STELL_BUILD_RENDERING
    _graphics = std::make_unique<GraphicsEngine>();
#else
    throw std::invalid_argument("Graphics was enabled but stellarium has been built without rendering. Cannot continue.");
#endif
}

Body* StellariumSimulation::addBody(const std::string& name, const SpatialInertia& spatial_inertia, const Joint::Info& joint_info)
{
    return _multibody->addBody(name, spatial_inertia, joint_info);
}

Joint* StellariumSimulation::addJoint(const Joint::Info& joint_info) {
    return _multibody->addJoint(joint_info);
}

void StellariumSimulation::addIntegrator(const STELL_INTEGRATOR_TYPE& type, const double dt)
{
    if (type == STELL_INTEGRATOR_TYPE::rk4)
    {
        _integrator = std::make_unique<RK4>(
            [this]() { return _multibody->_getState(); }, 
            [this]() { return _multibody->_getStateDot(); }, 
            [this](const Vector& v) { return _multibody->_setState(v); },
            [this](const Vector& v) { return _multibody->_setStateDot(v); }, 
            dt
        );
    }
    else
    {
        throw std::invalid_argument("invalid integrator type");
    }
}

void StellariumSimulation::_step()
{
    if (!_integrator)
    {
        throw std::invalid_argument("Cannot step: no integrator has been set");
    }

    _integrator->integrate(_t);
    _multibody->updateFrames();
}



void StellariumSimulation::run(double t)
{

    const double t_f = time() + t;

    // Make sure the render thread sees correct poses before the first physics step lands.
    _multibody->updateFrames();

    double time_counter = 0.0;
    int step_counter = 0;

    if (_graphics)
    {
        _graphics->startRendering();

        std::thread physics_thread([&]()
        {
            // Cap the physics thread's real-time rate so it can't win every mutex
            // re-lock race against the render thread (non-fair std::mutex barging).
            const auto target_period = std::chrono::duration<double>(_integrator->getDeltaT());
            auto next_tick = std::chrono::steady_clock::now();

            // Run the physics thread with graphics.
            // time is propagated in floating point so after many steps it can land a hair below t_f and trigger one spurious extra step.
            while (t_f - time() > 0.5 * _integrator->getDeltaT() && _graphics->shouldRender())
            {
                auto tic = std::chrono::steady_clock::now();

                {
                    std::lock_guard<std::mutex> lock(_graphics->poseMutex());
                    _step();
                }

                next_tick += std::chrono::duration_cast<std::chrono::steady_clock::duration>(target_period);
                std::this_thread::sleep_until(next_tick);

                auto toc = std::chrono::steady_clock::now();
                double seconds = std::chrono::duration<double>(toc - tic).count();
                time_counter += seconds;
                step_counter++;
                if (step_counter * target_period.count() >= 1.0) {
                    _graphics->setHudText("sim_time", std::format("time: {:.2f} s", time()), 10.0, 50.0, Vector3(1, 1, 1), 0.6);
                    _graphics->setHudText("physics_fps", std::format("physics: {:.2f} fps", step_counter / time_counter), 10.0, 70.0, Vector3(1, 1, 1), 0.6f);
                    time_counter = 0.0;
                    step_counter = 0;
                }
            }

            _graphics->stopRendering();
        });

        _graphics->run();      // blocks on the main thread until the window closes
        physics_thread.join();
    }
    else 
    {
        // Run without graphics
        while (t_f - time() > 0.5 * _integrator->getDeltaT())
        {
            _step();
        }
    }
}

#ifdef STELL_BUILD_RENDERING
Model* StellariumSimulation::loadModel(const std::string& path, Frame& frame)
{
    if (!_graphics)
    {
        throw std::runtime_error("Cannot load model: please call addGraphics() before loadModel().");
    }
    return _graphics->loadModel(path, frame);
}
#endif

StellariumSimulation::~StellariumSimulation()
{
#ifdef STELL_BUILD_RENDERING
    _graphics.reset();
#endif
}

} // end namespace Stellarium
