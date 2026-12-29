#pragma once

#include <string>
#include <vector>

#include "Frame.h"
#include "SpatialInertia.h"
#include "SpatialTransform.h"
#include "SpatialVector.h"
#include "Vector3.h"
#include "Quaternion.h"
#include "Joint.h"

namespace Stellarium
{

/**
 * @brief A class representing a rigid body.
 */
class Body
{

    public:


        /*
        ==============
            Methods
        ==============
        */

        const std::string getName() const { return _name; };

        /*
        ==========================================================================================
            External forces
        ==========================================================================================
            Forces and torques accumulate until clearForces() is called -- they are NOT reset by a
            physics step, so a constant force only has to be applied once.

            A "force" is taken to act along a line through the BODY FRAME ORIGIN, and a "torque" is
            a pure couple. The body-frame and inertial-frame accumulators are kept apart because
            only the latter has to be rotated into body coordinates each step, which cannot be done
            at the time the force is applied.
        */

        /**
        * @brief Adds a force acting at the body frame origin, expressed in the body frame.
        */
        void addBodyFrameForce(const Vector3& force) { _body_frame_force.setLinearPart(_body_frame_force.getLinearPart() + force); };

        /**
        * @brief Adds a pure torque, expressed in the body frame.
        */
        void addBodyFrameTorque(const Vector3& torque) { _body_frame_force.setAngularPart(_body_frame_force.getAngularPart() + torque); };

        /**
        * @brief Adds a force acting at the body frame origin, expressed in the inertial frame.
        */
        void addInertialFrameForce(const Vector3& force) { _inertial_frame_force.setLinearPart(_inertial_frame_force.getLinearPart() + force); };

        /**
        * @brief Adds a pure torque, expressed in the inertial frame.
        */
        void addInertialFrameTorque(const Vector3& torque) { _inertial_frame_force.setAngularPart(_inertial_frame_force.getAngularPart() + torque); };

        /**
        * @brief Clears all forces and torques acting on the body.
        */
        void clearForces() { _body_frame_force = SpatialForce(); _inertial_frame_force = SpatialForce(); };

        /**
        * @brief The accumulated external force/torque expressed in the BODY frame.
        */
        SpatialForce getBodyFrameExternalForce() const { return _body_frame_force; };

        /**
        * @brief The accumulated external force/torque expressed in the INERTIAL frame.
        */
        SpatialForce getInertialFrameExternalForce() const { return _inertial_frame_force; };

        /*
        ==========================================================================================
            Pose (written by the simulation's forward-kinematics pass, read by the render layer)
        ==========================================================================================
        */

        Vector3 getPosition() const { return _body_frame.getPose().getTranslation(); };
        Vector3 getVelocity() const { return _body_frame.getSpatialVelocity().getLinearPart(); };
        Quaternion getAttitude() const { return _body_frame.getPose().getRotation(); };
        Vector3 getAngularVelocity() const { return _body_frame.getSpatialVelocity().getAngularPart(); };
        Vector3 getAcceleration() const { return _body_frame.getSpatialAcceleration().getLinearPart(); };
        Vector3 getAngularAcceleration() const { return _body_frame.getSpatialAcceleration().getAngularPart(); };

        /**
        * @brief Writes this body's pose from its spatial transform and velocity relative to the
        * inertial base, converting into the conventions documented on Frame.
        *
        * @param base_to_body The transform mapping base-frame quantities into this body's frame
        *                     (Featherstone's i_X_0).
        * @param velocity     This body's spatial velocity, expressed in body coordinates.
        */
        void setPoseFromBase(const SpatialTransform& base_to_body, const SpatialMotion& velocity, const SpatialMotion& acceleration) {
            const Quaternion attitude = base_to_body.getRotation();
            const Quaternion body_to_base = attitude.getInverse();
            const Vector3 position = base_to_body.getTranslation();

            // Frame stores linear velocity in inertial components and angular velocity in frame
            // components; the spatial velocity is entirely in body components.
            _body_frame.setPose(base_to_body);
            _body_frame.setSpatialVelocity(SpatialMotion(velocity.getAngularPart(), body_to_base * velocity.getLinearPart()));
            _body_frame.setSpatialAcceleration(SpatialMotion(acceleration.getAngularPart(), body_to_base * acceleration.getLinearPart()));

            // The center of mass rides along, offset by c in body coordinates. Its velocity picks
            // up the omega x c term since it is a different body-fixed point.
            const SpatialTransform body_to_cm = SpatialTransform(Quaternion(), _spatial_inertia.getCenterOfMass());
            _center_of_mass_frame.setPose(body_to_cm * base_to_body);
            _center_of_mass_frame.setSpatialVelocity(body_to_cm * velocity);
            _center_of_mass_frame.setSpatialAcceleration(body_to_cm * acceleration);
        }

        Frame& getBodyFrame() { return _body_frame; };
        const Frame& getBodyFrame() const { return _body_frame; };

        Frame& getCenterOfMassFrame() { return _center_of_mass_frame; };
        const Frame& getCenterOfMassFrame() const { return _center_of_mass_frame; };

        std::vector<Joint*> getJoints() { return _joints; };

        SpatialInertia getSpatialInertia() const { return _spatial_inertia; };

    
    protected:

        /* 
        Constructors for Body are protected to prevent raw Body classes from being instantiated
        by users. Bodies should only be created by calling Multibody::addBody().
        */
        friend class Multibody;

        /**
        * @brief Constructs a Body object with the given name, mass, center of mass, and inertia.
        * @param name The name of the body.
        * @param mass The mass of the body.
        * @param cm The position of center of mass of the body.
        * @param inertia The inertia matrix of the body.
        */
        Body(const std::string& name, const SpatialInertia& spatial_inertia)
        : _name(name), 
        _spatial_inertia(spatial_inertia), 
        _body_frame(name), 
        _center_of_mass_frame(name + "_center_of_mass", SpatialTransform(Quaternion(), spatial_inertia.getCenterOfMass())) 
        {
        };

    private:

        /**
        * @brief The name of the body.
        */
        const std::string _name;

        /**
        * @brief The spatial inertia of the body.
        */
        SpatialInertia _spatial_inertia;
        
        SpatialForce _body_frame_force { };
        SpatialForce _inertial_frame_force { };

        /**
        * @brief The body frame
        */
        Frame _body_frame;

        /**
        * @brief The center of mass frame.
        Has the same orientation as the body frame but
        is located at the body's center of mass.
        */
        Frame _center_of_mass_frame;

        /**
        * @brief All joints connecting this body to predecessor bodies.
        */
        std::vector<Joint*> _joints = {};


};

} // end namespace Stellarium
