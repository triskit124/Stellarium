
#include "Body.h"
#include "Joint.h"
#include "Vector3.h"

#include <cstddef>
#include <functional>
#include <memory>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <algorithm>

namespace Stellarium {

struct SpanningTree
{
    std::vector<Body*> ordered_bodies = {}; // ordered such that each body comes after its parent in the spanning tree. The list does not include the base body
    std::unordered_map<Body*, Joint*> tree_joints = {}; // maps a body to the joint associated with the body and its parent
    std::unordered_map<Body*, std::unordered_set<Body*>> connectivity; // maps a body to all bodies it is connected to via a tree joint. Does not include any loop joints
    std::unordered_map<Body*, Body*> parents; // maps a body to its parent body in the spanning tree. Same as the 'parent array' in Featherstone eq. 4.2

    void orderBodies(Body* base)
    {
        this->ordered_bodies = { };
        this->ordered_bodies.reserve(this->tree_joints.size());
        this->parents = { };
        _processChildren(base);
    };


    private:

    void _processChildren(Body* parent_body)
    {
        for (Body* child : this->connectivity[parent_body])
        {
            if (std::find(this->ordered_bodies.begin(), this->ordered_bodies.end(), child) == this->ordered_bodies.end())
            {
                this->ordered_bodies.push_back(child);
                this->parents[child] = parent_body;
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
         * @brief Adds a body to the simulation.
         *
         * @param name The name of the body.
         * @param spatial_inertia The spatial inertia (mass, center of mass, inertia tensor) of the body.
         * @param joint_info The joint connecting this body to its predecessor.
         */
        Body* addBody(const std::string& name,
                      const SpatialInertia& spatial_inertia,
                      const Joint::Info& joint_info
        );

        Joint* addJoint(const Joint::Info& joint_info);

        /**
        * @brief Runs forward dynamics at the current state and returns the generalized
        * acceleration alpha_dot, concatenated over every jointed body in tree order.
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
         * @brief The fictitious root body: the fixed, inertial base of the kinematic tree.
         *
         * It carries no joint and never appears in the state vector. A body added with a null
         * Joint::Info::predecessor is attached to this body, i.e. "no predecessor" means "hung off the
         * world".
         */
        Body* getBase() { return _base_body.get(); };
        const Body* getBase() const { return _base_body.get(); };

        std::pair<size_t, size_t> getStateSize() const;

        void calculateSpanningTree();

        bool bodiesAreConnected(Body* body_1, Body* body_2) const { return _connectivity.at(body_1).contains(body_2) || _connectivity.at(body_2).contains(body_1); };

        size_t getNumBodies() const { return _bodies.size(); }; // Number of moving bodies (base body does not count)
        size_t getNumJoints() const { return _joints.size(); }; // Total number of joints, including both tree joints and loop joints
        size_t getNumLoops() const { return getNumJoints() - getNumBodies(); }; // Featherstone, Rigid Body Dynamics Algorithms, 2008, eq. 4.1

        const SpanningTree getSpanningTree() const { return _spanning_tree; };


    protected:

    private:

        friend class StellariumSimulation;

        Vector _getState() const;
        Vector _getStateDot() const;
        void _setState(const Vector& s);
        void _setStateDot(const Vector& state_dot);

        std::function<Vector3()> _gravity_callback;

        std::unique_ptr<Body> _base_body;
        std::unordered_set<std::unique_ptr<Body>> _bodies; // unordered list of moving bodies (base body is not stored here)
        std::unordered_set<std::unique_ptr<Joint>> _joints;
        std::unordered_set<Joint*> _loop_joints;
        std::unordered_map<Body*, std::unordered_set<Body*>> _connectivity;

        SpanningTree _spanning_tree;
};

} // namespace Stellarium
