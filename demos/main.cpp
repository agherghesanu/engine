#include <cyclone/core.h>
#include <cyclone/body.h>
#include <cyclone/collide_fine.h>
#include <cyclone/contacts.h>
#include <iostream>
#include <iomanip>

using namespace cyclone;
using namespace std;

void printVector(const char* label, const Vector3& v) {
    cout << label << ": ["
        << fixed << setprecision(2) << setw(5) << v.x << ", "
        << setw(5) << v.y << ", "
        << setw(5) << v.z << "]";
}

int main() {
    cout << "--- RIGID BODY COLLISION DEMO ---" << endl;
    cout << "Dropping a 10kg box from 5 meters high..." << endl;

    // 1. Setup the Rigid Body (The Physics Data)
    RigidBody boxBody;
    boxBody.setPosition(0, 5.0, 0); // 5 meters in the air
    // Give it a slight tilt so it hits on a corner and spins!
    boxBody.setOrientation(Quaternion(0.9238, 0, 0, 0.3826));
    boxBody.setMass(10.0);
    boxBody.setDamping(0.95, 0.95);

    Matrix3 tensor;
    tensor.setInverseInertiaTensor(Vector3(1, 1, 1), 10.0); // 2x2x2 box
    boxBody.setInertiaTensor(tensor);

    // 2. Setup the Collision Shape (The Geometry Data)
    CollisionBox boxShape;
    boxShape.body = &boxBody;
    boxShape.halfSize = Vector3(1, 1, 1);
    boxShape.offset = Matrix4(); // No local offset, centered on body

    // 3. Setup the Floor (The Half-Space Plane)
    CollisionPlane ground;
    ground.direction = Vector3(0, 1, 0); // Normal points UP
    ground.offset = 0.0;                 // Floor is at Y = 0

    // 4. Setup the Collision Resolution Pipeline
    const unsigned MAX_CONTACTS = 256;
    Contact contacts[MAX_CONTACTS];
    CollisionData cData;
    cData.contactArray = contacts;
    cData.friction = 0.9;
    cData.restitution = 0.6; // 0.6 = Bouncy! (1.0 is perfect bounce, 0.0 is thud)

    ContactResolver resolver(10); // Allow 10 iterations to solve bounces

    // 5. The Simulation Loop
    real duration = 0.016; // 60 FPS

    for (int i = 0; i < 150; i++) {
        // A. Apply Gravity (F = ma)
        Vector3 gravity(0, -9.81 * boxBody.getMass(), 0);
        boxBody.addForce(gravity);

        // B. Integrate (Move the box)
        boxBody.integrate(duration);

        // C. Update Geometry (Move the collision shape to match the body)
        boxShape.calculateInternals();

        // D. Detect Collisions
        cData.reset(MAX_CONTACTS);
        unsigned numContacts = CollisionDetector::boxAndHalfSpace(boxShape, ground, &cData);

        // E. Resolve Collisions (The Bounce!)
        if (numContacts > 0) {
            resolver.resolveContacts(cData.contactArray, numContacts, duration);
            cout << " * BOUNCE! * ";
        }
        else {
            cout << "             "; // Spacing for clean output
        }

        // Print the state every few frames
        if (i % 5 == 0) {
            cout << "T=" << setw(4) << (i * duration) << "s | ";
            printVector("Pos", boxBody.getPosition());
            cout << " | ";
            printVector("Vel", boxBody.getVelocity());
            cout << endl;
        }
    }

    return 0;
}