
#include "Body.h"
#include "Joint.h"
#include "Multibody.h"
#include "SpatialInertia.h"
#include "SpatialTransform.h"
#include "StellariumSimulation.h"
#include "TestHarness.h"
#include "Vector3.h"
#include <cstddef>
#include <unordered_set>
#include <vector>


using namespace Stellarium;

int main() {

    Test test("Spanning tree");

    StellariumSimulation sim;
    Multibody* mbd = sim.getMultibody();
    Body* base = mbd->getBase();
    std::vector<Body*> bodies;
    Joint::Info pin_joint {
        Joint::Type::Pin,
        base,
        nullptr,
        { Vector3(1, 0, 0) },
        SpatialTransform(),
        SpatialTransform(),
        { 0.0 },
        { 0.0 }
    };
    SpatialInertia inertia = SpatialInertia(1.0, Vector3(), InertiaMatrix());


    /* 
    Simple 3 body chain: 0 -> 1 -> 2 -> 3 
    */

    // add body 1
    bodies.emplace_back(sim.addBody("body_1", inertia, pin_joint));

    // add body 2
    pin_joint.predecessor = bodies.back();
    bodies.emplace_back(sim.addBody("body_2", inertia, pin_joint));

    // add body 3
    pin_joint.predecessor = bodies.back();
    bodies.emplace_back(sim.addBody("body_3", inertia, pin_joint));

    std::vector<Body*> correct_body_order { bodies };
    std::vector<Body*> correct_parent_order { base, bodies[0], bodies[1] };

    test.assertEquals("Simple 3 body chain: num bodies", mbd->getNumBodies(), 3);
    test.assertEquals("Simple 3 body chain: num loops", mbd->getNumLoops(), 0);
    test.assertTrue("Simple 3 body chain: body order", mbd->getOrderedBodies() == correct_body_order);
    test.assertTrue("Simple 3 body chain: parent order",  mbd->getParentArray() == correct_parent_order);
    test.assertEquals("Simple 3 body chain: tree joints", mbd->getTreeJoints().size(), 3);
    test.assertEquals("Simple 3 body chain: loop joints", mbd->getLoopJoints().size(), 0);

    /*
    Add a joint between 3 and 0 to form a loop: 0 -> 1 -> 2 -> 3 -> 0
    */

    pin_joint.predecessor = bodies.back();
    pin_joint.successor = base;
    Joint* new_joint = sim.addJoint(pin_joint);

    std::vector<Joint*> tree_joints = mbd->getTreeJoints();
    std::unordered_set<Joint*> loop_joints = mbd->getLoopJoints();

    test.assertEquals("Simple 4 body loop, num bodies", mbd->getNumBodies(), 3);
    test.assertEquals("Simple 4 body loop, num loops", mbd->getNumLoops(), 1);

    // Two valid spanning trees are possible: 0 -> 1 -> 2 -> 3 and 0 -> 3 -> 2 -> 1
    // The spanning tree algorithm in _calculateSpanningTree iterates over the unordered connectivity graph
    // so either ordering is possible
    bool bodies_ordered_correctly = false;
    Joint* loop_joint = nullptr;

    if (mbd->getOrderedBodies() == std::vector<Body*>({ bodies[0], bodies[1], bodies[2] }))
    {
        bodies_ordered_correctly = true;
        loop_joint = new_joint;
        correct_parent_order = { base, bodies[0], bodies[1] };
    }
    else if (mbd->getOrderedBodies() == std::vector<Body*>({ bodies[2], bodies[1], bodies[0] })) 
    {
        bodies_ordered_correctly = true;
        loop_joint = bodies[0]->getJoints()[0];
        correct_parent_order = { base, bodies[2], bodies[1] };
    }
    test.assertTrue("Simple 4 body loop: body order", bodies_ordered_correctly);
    test.assertTrue("Simple 4 body loop: parent order", mbd->getParentArray() == correct_parent_order);
    test.assertTrue("Simple 4 body loop: tree joints", std::find(tree_joints.begin(), tree_joints.end(), loop_joint) == tree_joints.end());
    test.assertTrue("Simple 4 body loop: loop joint", std::unordered_set<Joint*>({ loop_joint }) == loop_joints);

    return test.getNumFails();
}
