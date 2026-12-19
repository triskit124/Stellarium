
#include "Body.h"
#include "Joint.h"
#include "Multibody.h"
#include "SpatialInertia.h"
#include "SpatialTransform.h"
#include "StellariumSimulation.h"
#include "TestHarness.h"
#include "Vector3.h"
#include <unordered_set>
#include <vector>


using namespace Stellarium;

int main() {

    Test test("Spanning tree");

    /* 
    Simple 3 body chain: 0 -> 1 -> 2 -> 3 
    */

    StellariumSimulation sim;
    Multibody* mbd = sim.getMultibody();
    Body* base = mbd->getBase();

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

    std::vector<Body*> bodies;

    bodies.emplace_back(sim.addBody("body_1", inertia, pin_joint));

    pin_joint.predecessor = bodies.back();
    bodies.emplace_back(sim.addBody("body_2", inertia, pin_joint));

    pin_joint.predecessor = bodies.back();
    bodies.emplace_back(sim.addBody("body_3", inertia, pin_joint));

    test.assertEquals("Simple 3 body chain, num bodies", mbd->getNumBodies(), 3);
    test.assertEquals("Simple 3 body chain, num loops", mbd->getNumLoops(), 0);

    const SpanningTree& spanning_tree = mbd->getSpanningTree();

    test.assertTrue("Simple 3 body chain body order", spanning_tree.ordered_bodies == bodies);
    test.assertTrue("Simple 3 body chain parent 1", spanning_tree.parents.at(bodies[0]) == base);
    test.assertTrue("Simple 3 body chain parent 2", spanning_tree.parents.at(bodies[1]) == bodies[0]);
    test.assertTrue("Simple 3 body chain parent 3", spanning_tree.parents.at(bodies[2]) == bodies[1]);

    /*
    Add a joint between 3 and 0 to form a loop: 0 -> 1 -> 2 -> 3 -> 0
    */

    pin_joint.predecessor = bodies.back();
    pin_joint.successor = base;

    sim.addJoint(pin_joint);

    test.assertEquals("Simple 4 body loop, num bodies", mbd->getNumBodies(), 3);
    test.assertEquals("Simple 4 body loop, num loops", mbd->getNumLoops(), 1);
    test.assertTrue("Simple 4 body loop body order", spanning_tree.ordered_bodies == bodies);
    test.assertTrue("Simple 4 body loop parent 1", spanning_tree.parents.at(bodies[0]) == base);
    test.assertTrue("Simple 4 body loop parent 2", spanning_tree.parents.at(bodies[1]) == bodies[0]);
    test.assertTrue("Simple 4 body loop parent 3", spanning_tree.parents.at(bodies[2]) == bodies[1]);
    test.assertTrue("Simple 4 body loop root connectivity 1", spanning_tree.connectivity.at(base).at(bodies[0]) == spanning_tree.tree_joints.at(bodies[0]));
    test.assertTrue("Simple 4 body loop root connectivity 2", mbd->getConnectivity().at(base).at(bodies[2]) == *mbd->getLoopJoints().begin());

    return test.getNumFails();

}
