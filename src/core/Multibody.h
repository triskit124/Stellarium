#pragma once

#include "Body.h"
#include "Frame.h"

#include <cstddef>
#include <functional>
#include <memory>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace Stellarium {

/**
* @brief Represents a spanning tree for a multibody. This is a kinematic tree,
* meaning that the graph is connected, undirected, and acyclic. Bodies are
* the nodes and Joints are the edged. Any joints
* that were removed from the full connectivity graph to form this spanning
* tree will be placed in _loop_joints. The bodies are ordered such that each
* body appears after its parent in the spanning tree.
* See Featherstone, Rigid Body Dynamics Algorithms, 2008, Ch 4.
*/
struct SpanningTree
{
    Body* base_body; // the base (root) body of the tree
    std::vector<Body*> ordered_bodies = {}; // ordered such that each body comes after its parent in the spanning tree. The list does not include the base body
    std::unordered_map<Body*, Joint*> tree_joints = {}; // maps a body to the joint associated with the body and its parent
    std::unordered_map<Body*, std::unordered_map<Body*, Joint*>> connectivity; // maps a body to all bodies it is connected to via a tree joint, and the joint connecting them. Does not include any loop joints
    std::unordered_map<Body*, Body*> parents; // maps a body to its parent body in the spanning tree. Same as the 'parent array' in Featherstone eq. 4.2

    void clear()
    {
        this->base_body = nullptr;
        this->ordered_bodies = {};
        this->tree_joints = {};
        this->connectivity = {};
        this->parents = {};
    };

    void orderBodies(Body* base)
    {
        this->base_body = base;
        this->ordered_bodies = { };
        this->ordered_bodies.reserve(this->connectivity.size());
        this->parents = { };
        this->tree_joints = { };
        _processChildren(base);
    };


    private:

    void _processChildren(Body* parent_body)
    {
        for (auto& [child, joint] : this->connectivity[parent_body])
        {
            if (child != this->base_body && !this->parents.contains(child))
            {
                // The parent is only known once the tree is walked from the base, so the
                // child -> parent-joint mapping is recorded here rather than when the joint is added.
                this->ordered_bodies.push_back(child);
                this->parents[child] = parent_body;
                this->tree_joints[child] = joint;
                _processChildren(child);
            }
        }
    };

};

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
                      const Joint::Info& joint_info
        );

        /**
        * @brief Adds a joint to the simulation. This is used to create a connection between two
        * existing bodies in the multibody. The bodies must not already have a connection between them.
        *
        * @param joint_info configuration for the joint
        * @returns a non-owning raw point to the joint that is created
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
        * @brief (re)calculates the spanning tree for the multibody. Any loops in the system will be placed
        * in _loop_joints. All other joints will be in _spanning_tree.tree_joints. Bodies will be ordered such
        * that each body comes before its child in _spanning_tree.ordered_bodies. The connectivity graph of the
        * spanning tree will not include any joints that are classified as loop joints.
        */
        void calculateSpanningTree();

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
        * @brief returns a vector of non-owning pointers to every Body currently in the multibody.
        */
        std::vector<Body*> getBodies() const {
            std::vector<Body*> vec { _bodies.size() };
            for (size_t i = 0; i < _bodies.size(); ++i )
            {
                vec[i] = _bodies[i].get();
            }
            return vec; 
        };

        /**
        * @brief returns a vector of non-owning pointers to every Joint currently in the multibody.
        */
        std::vector<Joint*> getJoints() const {
            std::vector<Joint*> vec { _joints.size() };
            for (size_t i = 0; i < _joints.size(); ++i )
            {
                vec[i] = _joints[i].get();
            }
            return vec; 
        };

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

        /**
        * @brief Returns a const-reference to the spanning tree for the multibody. This is a kinematic tree,
        * meaning that the graph is connected, undirected, and acyclic. Bodies are
        * the nodes and Joints are the edged. Any joints
        * that were removed from the full connectivity graph to form this spanning
        * tree will be placed in _loop_joints. The bodies are ordered such that each
        * body appears after its parent in the spanning tree.
        * See Featherstone, Rigid Body Dynamics Algorithms, 2008, Ch 4.
        */
        const SpanningTree& getSpanningTree() const { return _spanning_tree; };


    protected:

    private:

        friend class StellariumSimulation;

        Vector _getState() const; // gets the current total state vector for the multibody: [q, alpha]
        Vector _getStateDot() const; // gets the current total state_dot vector for the multibody: [q_dot, alpha_dot]
        void _setState(const Vector& s); // sets the current total state vector for the multibody
        void _setStateDot(const Vector& state_dot); // gets the current total state_dot vector for the multibody

        std::function<Vector3()> _gravity_callback; // a function that returns the current gravity acceleration when called.

        /* Pointers owned by this class */

        /** 
        * @brief The non-moving base (root) body for the multibody. 
        * This is the only body in the multibody that doesn't
        * have a parent joint. The base body does not show up
        * in state vectors and is not counted towards getNumBodies,
        */ 
        std::unique_ptr<Body> _base_body;

        /** 
        * @brief List of all moving bodies in the multibody. Base body is not stored here.
        * Sorted by creation order, NOT by spanning tree order. If you need
        * to iterate over the spanning tree in the correct order, use 
        * _spanning_tree.ordered_bodies instead.
        */ 
        std::vector<std::unique_ptr<Body>> _bodies;

        /**
        * @brief List of all joints in the multibody.
        * Sorted by creation order, NOT by spanning tree order. If you need
        * to iterate over joints in the spanning tree in the correct order, use 
        * _spanning_tree.joints instead.
        */
        std::vector<std::unique_ptr<Joint>> _joints;

        /* Non-owning pointers, useful for dynamics algorithms */

        /**
        * @brief Unordered set of all loop joints in the multibody.
        */
        std::unordered_set<Joint*> _loop_joints;

        /**
        * @brief Maps a body to all other bodies it is connected to.
        * Does not encode the direction of the connection. For parent/child
        * ordering, see _spanning_tree.parents and for predecessor/successor,
        * use joint.info.{predecessor, successor} for the relevant joint.
        */
        std::unordered_map<Body*, std::unordered_map<Body*, Joint*>> _connectivity;

        /**
        * @brief The spanning tree for the multibody. This is a kinematic tree,
        * meaning that the graph is connected, undirected, and acyclic. Bodies are
        * the nodes and Joints are the edged. Any joints
        * that were removed from the full connectivity graph to form this spanning
        * tree will be placed in _loop_joints. The bodies are ordered such that each
        * body appears after its parent in the spanning tree.
        * See Featherstone, Rigid Body Dynamics Algorithms, 2008, Ch 4.
        */
        SpanningTree _spanning_tree;
};

} // namespace Stellarium
