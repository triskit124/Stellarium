#include "Multibody.h"
#include "Body.h"
#include "InertiaMatrix.h"
#include "Joint.h"
#include "Matrix.h"
#include "SpatialInertia.h"
#include "SpatialTransform.h"
#include "SpatialVector.h"
#include "SquareMatrix.h"
#include "Vector.h"
#include "Vector3.h"

#include <cstddef>
#include <map>
#include <stdexcept>
#include <string>
#include <memory>
#include <cassert>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>


namespace Stellarium
{

Multibody::Multibody(const std::function<Vector3()>& gravity_callback) : _gravity_callback(gravity_callback) {
    // Add a ficticious root body. This will serve as the inertial root for the simulation. It has
    // no joint (Joint::Info::predecessor defaults to nullptr, which Body::attachToPredecessor reads as
    // "fixed base"), so it never appears in the state vector or in the dynamics passes.

    // NOTE: can't use std::make_unique here since Body() constructor is protected.
    // Multibody is a friend of Body but std::make_unique is not
    _base_body = std::unique_ptr<Body>(new Body("root", SpatialInertia(0.0, Vector3(), InertiaMatrix())));
}

Body* Multibody::addBody(const std::string& name, const SpatialInertia& spatial_inertia, const Joint::Info& joint_info)
{    
    auto result = _bodies.emplace(std::unique_ptr<Body>(new Body(name, spatial_inertia)));
    addJoint(joint_info);

    return (*result.first).get();
}

Joint* Multibody::addJoint(const Joint::Info& joint_info)
{
    Body* predecessor = joint_info.predecessor;
    Body* successor = joint_info.successor;

    // A null predecessor/successor means attach to the world root
    predecessor = predecessor ? predecessor : getBase();
    successor = successor ? successor : getBase();

    if (predecessor == successor)
    {
        throw std::invalid_argument("Cannot create joint. The predecessor and successor were both given as " + predecessor->getName());
    }

    if (bodiesAreConnected(predecessor, successor))
    {
        throw std::invalid_argument("Cannot create joint between " + predecessor->getName() + " and " + successor->getName() + ". A joint between these bodies already exists.");
    }

    std::unique_ptr<Joint> new_joint;

    switch (joint_info.type) {
        case Joint::Type::Pin:
            new_joint = std::make_unique<PinJoint>(joint_info);
            break;
        case Joint::Type::Slider:
            new_joint = std::make_unique<SliderJoint>(joint_info);
            break;
        case Joint::Type::Ball:
            new_joint = std::make_unique<BallJoint>(joint_info);
            break;
        case Joint::Type::Free:
            new_joint = std::make_unique<FreeJoint>(joint_info);
            break;
        default:
            throw std::invalid_argument("Joint type is not yet implemented.");
    }

    // store the joint in the multibody as an owning unique_ptr
    auto result = _joints.emplace(std::move(new_joint));

    // successor bodies get a non-owning raw pointer for reference
    successor->_joints.push_back(new_joint.get());

    // record the non-directed connectivity
    _connectivity[predecessor].insert(successor);
    _connectivity[successor].insert(predecessor);

    // need to recalculate the multibody spanning tree now that a new joint has been introduced
    calculateSpanningTree();

    return (*result.first).get();
}

void Multibody::calculateSpanningTree()
{
    _spanning_tree = {};
    _loop_joints = {};

    // spanning tree always starts with base body
    _spanning_tree.connectivity[getBase()] = {};

    // Find all loops in the connectivity graph.
    // These loops must be removed from the graph to form the spanning tree.
    // Using the Union-Find Cycle Detection algorithm for undirected graphs.
    // See: https://www.w3schools.com/dsa/dsa_algo_graphs_cycledetection.php
    std::unordered_map<Body*, std::unordered_set<Body*>> body_sets;
    for (auto& body : _bodies)
    {
        body_sets[body.get()] = { body.get() };
    }

    for (auto& joint : _joints)
    {
        Body* p = joint->getInfo().predecessor;
        Body* s = joint->getInfo().successor;

        if (body_sets[p].contains(s) || body_sets[s].contains(p))
        {
            // Union-Find Cycle Detection algo says that 
            // the current edge is a loop edge if the two body sets contain each other
            _loop_joints.insert(joint.get());
        }
        else 
        {
            // This joint is not involved in a loop.
            // Add it to the spanning tree.
            _spanning_tree.tree_joints[s] = joint.get();
            _spanning_tree.connectivity[p].insert(s);
            _spanning_tree.connectivity[s].insert(p);
        }

        // Union-Find Cycle Detection: take the union of the two sets and continue
        std::unordered_set<Body*> body_set_union = body_sets[p];
        body_set_union.insert(body_sets[s].begin(), body_sets[s].end());
        body_sets[p] = body_set_union;
        body_sets[s] = body_set_union;
    }

    // All loops should now have been identified
    assert(_loop_joints.size() == getNumLoops());
    assert(_spanning_tree.tree_joints.size() == getNumJoints() - getNumLoops());

    // Order the bodies in the spanning tree now that the spanning tree connectivity has been constructed
    _spanning_tree.orderBodies(getBase());

    assert(_spanning_tree.ordered_bodies.size() == getNumBodies());
    assert(_spanning_tree.tree_joints.size() == getNumBodies());
    assert(_spanning_tree.connectivity.size() == getNumBodies());
    assert(_spanning_tree.parents.size() == getNumBodies());
}

/*
================================================================================================
    State vector layout

    [ q for every jointed body ; alpha for every jointed body ], each block in _bodies order.

    Following Featherstone, Rigid Body Dynamics Algorithms, 2008, eq. 3.8, the second half is the
    *velocity coordinate* vector alpha, not d(q)/dt -- the two differ whenever a joint uses a
    redundant parameterization. The halves are therefore sized independently by nq and nv, which
    differ for FreeJoint (nq = 7, nv = 6).
================================================================================================
*/

std::pair<size_t, size_t> Multibody::getStateSize() const
{
    size_t num_q = 0;
    size_t num_alpha = 0;
    for (auto& joint : _joints)
    {
        num_q += joint->getQ().getSize();
        num_alpha += joint->getDegreesOfFreedom();
    }
    return std::make_pair(num_q, num_alpha);
}

Vector Multibody::_getState() const
{
    auto [num_q, num_alpha] = getStateSize();
    Vector state = Vector(num_q + num_alpha);

    size_t q_idx = 0;
    size_t alpha_idx = num_q;

    for (auto& joint : _joints)
    {
        if (joint)
        {
            Vector joint_q = joint->getQ();
            for (size_t i = 0; i < joint_q.getSize(); ++i)
            {
                state[q_idx] = joint_q[i];
                q_idx++;
            }

            Vector joint_alpha = joint->getAlpha();
            for (size_t i = 0; i < joint_alpha.getSize(); ++i)
            {
                state[alpha_idx] = joint_alpha[i];
                alpha_idx++;
            }
        }
    }
    return state;
}

Vector Multibody::_getStateDot() const
{
    auto [num_q, num_alpha] = getStateSize();
    Vector state_dot = Vector(num_q + num_alpha);

    size_t q_dot_idx = 0;
    size_t alpha_dot_idx = num_q;

    for (auto& joint : _joints)
    {
        if (joint)
        {
            Vector joint_q_dot = joint->getQDot();
            for (size_t i = 0; i < joint_q_dot.getSize(); ++i)
            {
                state_dot[q_dot_idx] = joint_q_dot[i];
                q_dot_idx++;
            }
        }
    }

    Vector alpha_dot = computeForwardDynamics();
    for (size_t i = 0; i < alpha_dot.getSize(); ++i)
    {
        state_dot[alpha_dot_idx] = alpha_dot[i];
        alpha_dot_idx++;
    }

    return state_dot;
}

void Multibody::_setState(const Vector& s)
{
    auto [num_q, num_alpha] = getStateSize();

    if (s.getSize() != num_q + num_alpha)
    {
        throw std::invalid_argument("Cannot set state: expected a vector of size " + std::to_string(num_q + num_alpha) + " but got " + std::to_string(s.getSize()));
    }

    size_t q_idx = 0;
    size_t alpha_idx = num_q;

    for (auto& joint : _joints)
    {
        if (!joint)
        {
            continue;
        }

        Vector q = Vector(joint->getQ().getSize());
        for (size_t i = 0; i < q.getSize(); ++i)
        {
            q[i] = s[q_idx];
            q_idx++;
        }
        joint->setQ(q);

        Vector alpha = Vector(joint->getDegreesOfFreedom());
        for (size_t i = 0; i < alpha.getSize(); ++i)
        {
            alpha[i] = s[alpha_idx];
            alpha_idx++;
        }
        joint->setAlpha(alpha);
    }
}

void Multibody::_setStateDot(const Vector& state_dot)
{
    auto [num_q, num_alpha] = getStateSize();

    size_t alpha_dot_idx = num_q;

    if (state_dot.getSize() != num_q + num_alpha)
    {
        throw std::invalid_argument("Cannot set alpha_dot: expected a vector of size " + std::to_string(num_q + num_alpha) + " but got " + std::to_string(state_dot.getSize()));
    }

    for (auto& joint : _joints)
    {
        if (!joint)
        {
            continue;
        }

        // Only set alpha_dot, q_dot is not really of interest
        // alpha_dot is for information only, so that users can
        // query acceleration of bodies/frames if desired
        Vector joint_alpha_dot = Vector(joint->getDegreesOfFreedom());
        for (size_t i = 0; i < joint_alpha_dot.getSize(); ++i)
        {
            joint_alpha_dot[i] = state_dot[alpha_dot_idx];
            alpha_dot_idx++;
        }
        joint->setAlphaDot(joint_alpha_dot);
    }
}

Vector Multibody::computeForwardDynamics() const
{
    // Forward dynamics via the Articulated Body Algorithm
    // See: Featherstone, Rigid Body Dynamics Algorithms, 2008, table 7.1
    //
    // _bodies[0] is the fixed base (no joint, zero velocity). All other bodies are assumed to
    // appear after their parent in _bodies (i.e. parents are always processed before their
    // children)
    
    // TODO: this implementation of the Articulated Body Algorithm does not currently support loops
    if (getNumLoops() > 0)
    {
        throw std::runtime_error("Cannot compute forward dynamics, the multibody has " + std::to_string(getNumLoops()) + " loops.");
    }

    std::unordered_map<const Body*, SpatialMotion> v { }; // spatial velocity of each body, size [6 x 1]
    std::unordered_map<const Body*, SpatialTransform> i_X_p { }; // transform from body i's parent to body i
    std::unordered_map<const Body*, SpatialTransform> i_X_0 { }; // transform from root body to body i
    std::unordered_map<const Body*, SpatialMotion> c { }; // velocity-product accelerations for each body, size [6 x 1]
    std::unordered_map<const Body*, Matrix> I_A { };   // articulated-body inertia, size [6 x 6] Note: ABIs have 21 independent parameters, not 10, so we shouldn't represent them with the SpatialInertia class
    std::unordered_map<const Body*, SpatialForce> p_A { };   // articulated-body bias force, size [6 x 1]
    std::unordered_map<const Body*, Matrix> U { };     // subexpression given in Featherstone eq. 7.43, size [6 x dof]
    std::unordered_map<const Body*, Matrix> D_inv { }; // subexpression given in Featherstone eq. 7.44, size [dof x dof]
    std::unordered_map<const Body*, Vector> u { };     // subexpression given in Featherstone eq. 7.45, size [dof x 1]
    std::unordered_map<const Body*, SpatialMotion> a { }; // spatial acceleraion of each body, size [6 x 1]

    const Body* base = getBase();
    v[base] = SpatialMotion();
    i_X_0[base] = SpatialTransform();

    // first pass: outward, root to tip
    // calculates velocity-product accelerations (c) and bias forces (p)
    for (size_t i = 0; i < getNumBodies(); ++i)
    {
        Body* body = _spanning_tree.ordered_bodies.at(i);
        Joint* joint = _spanning_tree.tree_joints.at(body);
        if (!joint)
        {
            throw std::runtime_error("Body '" + body->getName() + "' has no joint. Only the root body may be jointless.");
        }
        const Body* parent = _spanning_tree.parents.at(body);
        const Body* predecessor = joint->getInfo().predecessor;

        SpatialMotion v_J, c_J;

        // The Articulated Body algorithm is formulated assuming that joints have forward polarity 
        // (i.e. that the body's parent in the spanning tree is the joint predecessor). If this is not the
        // case the joint is said to have reverse polarity, and some things need to be reversed.
        // See Featherstone, Rigid Body Dynamics Algorithms, 2008, table 4.2.
        bool forward_polarity = (parent == predecessor);
        if (forward_polarity)
        {
            i_X_p[body] = joint->getInfo().successor_to_joint.getInverse() * joint->getJointTransform() * joint->getInfo().predecessor_to_joint;
            v_J = joint->getJointVelocity();
            c_J = joint->getJointVelocityDot();
        }
        else
        {
            i_X_p[body] = joint->getInfo().predecessor_to_joint.getInverse() * joint->getJointTransform().getInverse() * joint->getInfo().successor_to_joint;
            v_J = joint->getJointTransform().getInverse() * -joint->getJointVelocity();
            c_J = joint->getJointTransform().getInverse() * -joint->getJointVelocityDot();
        }

        i_X_0[body] = i_X_p.at(body) * i_X_0.at(parent);

        v[body] = i_X_p.at(body) * v.at(parent) + v_J;
        c[body] = c_J + v.at(body).cross(v_J);

        I_A[body] = body->getSpatialInertia().getMatrix();

        // eq. 7.16. f_ext has to be expressed in body coordinates about the body frame origin:
        // the body-frame accumulator already is, and the inertial-frame one only needs rotating
        // (not a full Plucker transform) because both accumulators act at that same origin.
        const Quaternion E = i_X_0.at(body).getRotation();
        const SpatialForce f_ext_inertial = body->getInertialFrameExternalForce();
        const SpatialForce f_ext = body->getBodyFrameExternalForce()
                                 + SpatialForce(E * f_ext_inertial.getAngularPart(), E * f_ext_inertial.getLinearPart());

        p_A[body] = v.at(body).cross(body->getSpatialInertia() * v.at(body)) - f_ext;
    }

    // second pass: inward, tip to root -- fold each body's articulated inertia/bias force into its parent's
    for (size_t i = _spanning_tree.ordered_bodies.size(); i-- > 1; )
    {
        Body* body = _spanning_tree.ordered_bodies[i];
        Joint* joint = _spanning_tree.tree_joints.at(body);

        const Body* parent = _spanning_tree.parents.at(body);
        const Body* predecessor = joint->getInfo().predecessor;

        Matrix S;

        bool forward_polarity = (parent == predecessor);
        if (forward_polarity)
        {
            S = joint->getMotionSubspace();
        }
        else 
        {
            S = -joint->getJointTransform().getInverse().getMotionMatrix() * joint->getMotionSubspace();
        }

        U[body] = I_A.at(body) * S;
        Matrix D = S.getTranspose() * U.at(body);
        u[body] = joint->getGeneralizedForce() - S.getTranspose() * p_A.at(body).getVector();
        D_inv[body] = SquareMatrix(D).getInverse();

        if (parent != base)
        {
            Matrix I_a = I_A.at(body) - U.at(body) * D_inv.at(body) * U.at(body).getTranspose();
            SpatialForce p_a = p_A.at(body) + SpatialForce(I_a * c.at(body).getVector() + U.at(body) * (D_inv.at(body) * u.at(body)));

            // i_X_p maps parent -> body, so the inverse re-expresses I_a in parent coordinates (eq. 7.47).
            I_A[parent] = I_A.at(parent) + i_X_p.at(body).getInverse().transformSpatialInertia(I_a);
            p_A[parent] = p_A.at(parent) + i_X_p.at(body).getInverse() * p_a;
        }
    }

    // third pass: outward, root to tip. Calculate accelerations.
    //
    // Gravity is applied via Featherstone's trick (pp. 94): giving the base an acceleration of
    // -a_g makes every body's computed acceleration carry the gravitational term, with no explicit
    // body forces
    a[base] = SpatialMotion(Vector3(), -_gravity_callback());

    auto [num_q, num_alpha] = getStateSize();
    Vector alpha_dot = Vector(num_alpha);
    size_t alpha_dot_idx = 0;

    for (size_t i = 1; i < _spanning_tree.ordered_bodies.size(); ++i)
    {
        Body* body = _spanning_tree.ordered_bodies[i];
        Joint* joint = _spanning_tree.tree_joints.at(body);

        const Body* parent = _spanning_tree.parents.at(body);
        const Body* predecessor = joint->getInfo().predecessor;
        bool forward_polarity = (parent == predecessor);

        Matrix S;

        if (forward_polarity)
        {
            S = joint->getMotionSubspace();
        }
        else 
        {
            S = -joint->getJointTransform().getInverse().getMotionMatrix() * joint->getMotionSubspace();
        }

        SpatialMotion a_prime = (i_X_p.at(body) * a.at(parent)) + c.at(body);
        Vector alpha_dot_i = D_inv.at(body) * (u.at(body) - U.at(body).getTranspose() * a_prime.getVector());
        
        for (size_t i = 0; i < alpha_dot_i.getSize(); ++i)
        {
            alpha_dot[alpha_dot_idx] = alpha_dot_i[i];
            alpha_dot_idx++;
        }

        a[body] = a_prime + SpatialMotion(S * alpha_dot_i);
    }

    return alpha_dot;
}

void Multibody::updateFrames()
{
    // Forward kinematics. Recomputes the same i_X_0 / v chain as the first pass of the ABA, but
    // writes the result out to each Body's Frames in the conventions the render layer reads.
    std::map<const Body*, SpatialTransform> i_X_0 { };
    std::map<const Body*, SpatialMotion> v { };
    std::map<const Body*, SpatialMotion> a { };

    const Body* base = getBase();
    i_X_0[base] = SpatialTransform();
    v[base] = SpatialMotion();
    a[base] = SpatialMotion(Vector3(), -_gravity_callback());

    for (size_t i = 0; i < getNumBodies(); ++i)
    {
        Body* body = _spanning_tree.ordered_bodies.at(i);
        Joint* joint = _spanning_tree.tree_joints.at(body);
        if (!joint)
        {
            throw std::runtime_error("Body '" + body->getName() + "' has no joint. Only the root body may be jointless.");
        }
        
        const Body* parent = _spanning_tree.parents.at(body);
        const Body* predecessor = joint->getInfo().predecessor;
        bool forward_polarity = (parent == predecessor);
        
        Matrix S;
        SpatialTransform i_X_p;
        SpatialMotion v_J;

        if (forward_polarity)
        {
            S = joint->getMotionSubspace();
            i_X_p = joint->getInfo().successor_to_joint.getInverse() * joint->getJointTransform() * joint->getInfo().predecessor_to_joint;
            v_J = joint->getJointVelocity();
        }
        else 
        {
            S = -joint->getJointTransform().getInverse().getMotionMatrix() * joint->getMotionSubspace();
            i_X_p = joint->getInfo().predecessor_to_joint.getInverse() * joint->getJointTransform().getInverse() * joint->getInfo().successor_to_joint;
            v_J = joint->getJointTransform().getInverse() * -joint->getJointVelocity();
        }

        i_X_0[body] = i_X_p * i_X_0.at(parent);
        v[body] = i_X_p * v.at(parent) + 
        a[body] = i_X_p * a.at(parent) + SpatialMotion(S * joint->getAlphaDot()) + joint->getJointVelocityDot() + v.at(body).cross(joint->getJointVelocity());

        body->setPoseFromBase(i_X_0.at(body), v.at(body), a.at(body));
    }
}


} // end namespace Stellarium
