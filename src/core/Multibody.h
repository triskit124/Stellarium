#pragma once

#include "Body.h"
#include "Joint.h"

#include <cstddef>
#include <functional>
#include <memory>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace Stellarium {

class Multibody
{
    public:

        Multibody() = delete;
        Multibody(const std::function<Vector3()>& gravity_callback);
        virtual ~Multibody() = default;

        /**
         * @brief Adds a body to the simulation. Creates a joint defined by joint_info after the body is created.
         *
         * @param name The name of the body.
         * @param spatial_inertia The spatial inertia (mass, center of mass, inertia tensor) of the body.
         * @param joint_info The joint connecting this body to its predecessor.
         * @returns a non-owning raw pointer to the body that is created
         */
        Body* addBody(const std::string& name,
                      const SpatialInertia& spatial_inertia,
                      Joint::Info joint_info
        );

        /**
        * @brief Adds a joint to the simulation. This is used to create a connection between two
        * existing bodies in the multibody. The bodies must not already have a connection between them.
        *
        * @param joint_info configuration for the joint
        * @returns a non-owning raw pointer to the joint that is created
        */
        Joint* addJoint(const Joint::Info& joint_info);

        /**
        * @brief Runs forward dynamics at the current state and returns the generalized
        * acceleration alpha_dot, concatenated over every jointed body in tree order.
        *
        * @returns alpha_dot, a Vector of generalized acceleration values for the multibody system
        */
        Vector computeForwardDynamics() const;

        /**
        * @brief Forward kinematics: turns the current joint coordinates into world poses on every
        * Body's Frames.
        *
        * Called automatically at the end of every step; call it directly after setting joint
        * coordinates by hand if the poses are needed before the next step.
        */
        void updateFrames();

        /**
        * @brief Returns whether or not the two bodies are connected by a joint. Order does not matter.
        */
        bool bodiesAreConnected(Body* body_1, Body* body_2) const { return _connectivity.at(body_1).contains(body_2) || _connectivity.at(body_2).contains(body_1); };

        /** 
        * @brief The non-moving base (root) body for the multibody. 
        * This is the only body in the multibody that doesn't
        * have a parent joint. The base body does not show up
        * in state vectors and is not counted towards getNumBodies,
        */ 
        Body* getBase() { return _base_body.get(); };
        const Body* getBase() const { return _base_body.get(); };

        /**
        * @brief returns an ordered vector of non-owning pointers to every Body currently in the multibody.
        */
        std::vector<Body*> getOrderedBodies() const { return _ordered_bodies; };

        /**
        * @brief returns an ordered vector of non-owning pointers to every Joint currently in the multibody.
        */
        std::vector<Joint*> getOrderedJoints() const { return _ordered_joints; };

        std::vector<Body*> getParentArray() const { return _parents; };
        std::vector<Joint*> getTreeJoints() const { return _tree_joints; };

        /**
        * @brief returns a pair where the two elements are the current size of all position states (q)
        * and the current size of all velocity states (alpha), respectively.
        */
        std::pair<size_t, size_t> getStateSize() const;

        /**
        * @brief Returns the number of moving bodies currently in the multibody (base body does not count).
        */ 
        size_t getNumBodies() const { return _bodies.size(); };
        
        /**
        * @brief Returns the total number of joints currently in the multibody, including both tree joints and loop joints.
        */
        size_t getNumJoints() const { return _joints.size(); };

        /**
        * @brief Returns the number of kinematics loops currently in the multibody.
        * See Featherstone, Rigid Body Dynamics Algorithms, 2008, eq. 4.1
        */
        size_t getNumLoops() const { return getNumJoints() - getNumBodies(); }; 

        /**
        * @brief Returns a set of all loop joints currently in the multibody.
        */
        const std::unordered_set<Joint*>& getLoopJoints() const { return _loop_joints; };

        /**
        * @brief Returns the full connectivity graph of the multibody. Each body is mapped to a 
        * map where the keys are all other bodies the body is connected to regardless of joint direction,
        * and the values are the corresponding joint.
        */
        const std::unordered_map<Body*, std::unordered_map<Body*, Joint*>>& getConnectivity() const { return _connectivity; };

    protected:

    private:

        friend class StellariumSimulation;

        Vector _getState() const; // gets the current total state vector for the multibody: [q, alpha]
        Vector _getStateDot() const; // gets the current total state_dot vector for the multibody: [q_dot, alpha_dot]
        void _setState(const Vector& s); // sets the current total state vector for the multibody
        void _setStateDot(const Vector& state_dot); // gets the current total state_dot vector for the multibody

        /**
        * @brief (re)calculates the spanning tree for the multibody. Any loops in the system will be placed
        * in _loop_joints. All other joints will be ordered and placed in _tree_joints. Bodies will be ordered such
        * that each body comes before its child in _ordered_bodies.
        */
        void _calculateSpanningTree();

        std::function<Vector3()> _gravity_callback; // a function that returns the current gravity acceleration when called.

        /* 
        Pointers owned by this class 
        */

        /** 
        * @brief The non-moving base (root) body for the multibody. 
        * This is the only body in the multibody that doesn't
        * have a parent joint. The base body does not show up
        * in state vectors and is not counted towards getNumBodies,
        */ 
        std::unique_ptr<Body> _base_body;

        /** 
        * @brief Unordered set of all owning pointers for moving bodies in the multibody. 
        Base body is not stored here. To iterate over the spanning tree in the correct order, use 
        * _ordered_bodies.
        */ 
        std::unordered_set<std::unique_ptr<Body>> _bodies;

        /**
        * @brief Unordered set of all owning pointers for joints in the multibody.
        * To iterate over joints in the spanning tree in the correct order, use _tree_joints.
        */
        std::unordered_set<std::unique_ptr<Joint>> _joints;

        /* 
        Non-owning pointers, useful for dynamics algorithms 
        */

        /**
        * @brief The full non-directed connectivity of the multibody.
        * Maps a body to all other bodies it is connected to and the joint that connects them.
        */
        std::unordered_map<Body*, std::unordered_map<Body*, Joint*>> _connectivity { };

        /**
        * @brief Ordered list of bodies such that each body comes after its parent in the spanning tree. Does not include the base body.
        * Same order as in Featherstone, Rigid Body Dynamics Algorithms, 2008, section. 4.1.2.
        */
        std::vector<Body*> _ordered_bodies { };

        /**
        * @brief Ordered list of tree joints such that _tree_joints[i] connects _ordered_bodies[i] to its parent in the spanning tree.
        * Same order as in Featherstone, Rigid Body Dynamics Algorithms, 2008, section. 4.1.2.
        */
        std::vector<Joint*> _tree_joints { };

        /**
        * @brief Unordered set of all loop joints in the multibody. All joints in the multibody that aren't tree joints are loop joints.
        */
        std::unordered_set<Joint*> _loop_joints { };

        /**
        * @brief Ordered list of all joints in the multibody. Tree joints in spanning tree order first, then loop joints in arbitrary order.
        * This joint ordering detemines the state ordering for the multibody.
        * Same order as in Featherstone, Rigid Body Dynamics Algorithms, 2008, section. 4.1.2.
        */
        std::vector<Joint*> _ordered_joints { };

        /**
        * @brief Parent array for the spanning tree, ordered such that _parents[i] is the parent body of _ordered_bodies[i] in the spanning tree.
        * Same as the parent array in Featherstone, Rigid Body Dynamics Algorithms, 2008, eq. 4.2
        */
        std::vector<Body*> _parents { };
};

} // namespace Stellarium
