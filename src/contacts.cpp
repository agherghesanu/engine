#include <cyclone/contacts.h>
#include <cmath>

using namespace cyclone;

void Contact::setBodyData(RigidBody* one, RigidBody* two, real friction, real restitution) {
    body[0] = one;
    body[1] = two;
    this->friction = friction;
    this->restitution = restitution;
}

void Contact::calculateInternals(real duration) {
    // calculate contact basis
    calculateContactBasis();

    // store the relative position
    relativeContactPosition[0] = contactPoint - body[0]->getPosition();
    if (body[1]) {
        relativeContactPosition[1] = contactPoint - body[1]->getPosition();
    }

    // find relative velocity
    Vector3 velocity0 = body[0]->getVelocity() + (body[0]->getRotation() ^ relativeContactPosition[0]);

    Vector3 velocity1(0, 0, 0);
    if (body[1]) {
        velocity1 = body[1]->getVelocity() + (body[1]->getRotation() ^ relativeContactPosition[1]);
    }

    // velocity in contact space
    contactVelocity = contactToWorld.transformTranspose(velocity0 - velocity1);

    //calculate the desired change in velocity
    desiredDeltaVelocity = -contactVelocity.x * (1.0 + restitution);
}

void Contact::calculateContactBasis() {
    Vector3 contactTangent[2];

    // check if Z-axis is nearer to the X or Y axis
    if (std::abs(contactNormal.x) > std::abs(contactNormal.y)) {
        const real s = (real)1.0f / std::sqrt(contactNormal.z * contactNormal.z + contactNormal.x * contactNormal.x);

        contactTangent[0].x = contactNormal.z * s;
        contactTangent[0].y = 0;
        contactTangent[0].z = -contactNormal.x * s;

        contactTangent[1].x = contactNormal.y * contactTangent[0].x;
        contactTangent[1].y = contactNormal.z * contactTangent[0].x - contactNormal.x * contactTangent[0].z;
        contactTangent[1].z = -contactNormal.y * contactTangent[0].x;
    }
    else {
        const real s = (real)1.0 / std::sqrt(contactNormal.z * contactNormal.z + contactNormal.y * contactNormal.y);

        contactTangent[0].x = 0;
        contactTangent[0].y = -contactNormal.z * s;
        contactTangent[0].z = contactNormal.y * s;

        contactTangent[1].x = contactNormal.y * contactTangent[0].z - contactNormal.z * contactTangent[0].y;
        contactTangent[1].y = -contactNormal.x * contactTangent[0].z;
        contactTangent[1].z = contactNormal.x * contactTangent[0].y;
    }

    // columns are normal, tagent 1 and tangent 2
    contactToWorld.setComponents(contactNormal, contactTangent[0], contactTangent[1]);
}



/*
 * ============================================================================
 * PENETRATION RESOLUTION
 * ============================================================================
 */

void Contact::applyPositionChange(Vector3 linearChange[2], Vector3 angularChange[2], real penetration) {
    const real angularLimit = (real)0.2f;
    real angularMove[2];
    real linearMove[2];

    real totalInertia = 0;
    real linearInertia[2];
    real angularInertia[2];

    //calculate inertia
    for (unsigned i = 0; i < 2; i++) {
        if (body[i]) {
            Matrix3 inverseInertiaTensor;
            body[i]->getInertiaTensorWorld(&inverseInertiaTensor);

            Vector3 angularInertiaWorld = relativeContactPosition[i] ^ contactNormal;
            angularInertiaWorld = inverseInertiaTensor * angularInertiaWorld;
            angularInertiaWorld = angularInertiaWorld ^ relativeContactPosition[i];
            angularInertia[i] = angularInertiaWorld * contactNormal;

            linearInertia[i] = body[i]->getInverseMass();

            totalInertia += linearInertia[i] + angularInertia[i];
        }
    }

    
    if (totalInertia == 0) return;

    // push the objects apart
    for (unsigned i = 0; i < 2; i++) {
        if (body[i]) {
            real sign = (i == 0) ? 1 : -1;
            angularMove[i] = sign * penetration * (angularInertia[i] / totalInertia);
            linearMove[i] = sign * penetration * (linearInertia[i] / totalInertia);

            Vector3 projection = relativeContactPosition[i];
            projection -= contactNormal * (relativeContactPosition[i] * contactNormal);

            real maxMagnitude = angularLimit * projection.magnitude();
            if (angularMove[i] < -maxMagnitude) {
                real totalMove = angularMove[i] + linearMove[i];
                angularMove[i] = -maxMagnitude;
                linearMove[i] = totalMove - angularMove[i];
            }
            else if (angularMove[i] > maxMagnitude) {
                real totalMove = angularMove[i] + linearMove[i];
                angularMove[i] = maxMagnitude;
                linearMove[i] = totalMove - angularMove[i];
            }

            // Apply Linear Push
            linearChange[i] = contactNormal * linearMove[i];
            Vector3 pos = body[i]->getPosition();
            pos += linearChange[i];
            body[i]->setPosition(pos);

            // Calculate and Apply Angular Push
            Vector3 q = relativeContactPosition[i] ^ contactNormal;
            Matrix3 invInertia;
            body[i]->getInertiaTensorWorld(&invInertia);

            // Prevent divide by zero on objects that cannot rotate
            if (angularInertia[i] > 0) {
                angularChange[i] = invInertia * q * (angularMove[i] / angularInertia[i]);
            }
            else {
                angularChange[i] = Vector3(0, 0, 0);
            }

          
            Quaternion ori = body[i]->getOrientation();
            ori.addScaledVector(angularChange[i], 1.0);
            body[i]->setOrientation(ori);
        }
    }
}

// ----------------------------------------------------------------------------
// CONTACT RESOLVER
// ----------------------------------------------------------------------------

ContactResolver::ContactResolver(unsigned iterations, real velocityEpsilon, real positionEpsilon) {
    setIterations(iterations, iterations);
}

// Added the missing second constructor to prevent linker errors
ContactResolver::ContactResolver(unsigned velocityIterations, unsigned positionIterations, real velocityEpsilon, real positionEpsilon) {
    setIterations(velocityIterations, positionIterations);
}

void ContactResolver::setIterations(unsigned velocityIterations, unsigned positionIterations) {
    this->velocityIterations = velocityIterations;
    this->positionIterations = positionIterations;
}

void ContactResolver::resolveContacts(Contact* contactArray, unsigned numContacts, real duration) {
    if (numContacts == 0) return;

    // calculate velocities and tangent spaces
    for (unsigned i = 0; i < numContacts; i++) {
        contactArray[i].calculateInternals(duration);
    }

    // resolve positions
    Vector3 linearChange[2], angularChange[2];
    for (unsigned i = 0; i < numContacts; i++) {
        contactArray[i].applyPositionChange(linearChange, angularChange, contactArray[i].penetration);
    }

    // resolve velocities
    Vector3 velocityChange[2], rotationChange[2];
    for (unsigned i = 0; i < numContacts; i++) {
        contactArray[i].applyVelocityChange(velocityChange, rotationChange);
    }
}

void Contact::applyVelocityChange(Vector3 velocityChange[2], Vector3 rotationChange[2]) {
   
    Matrix3 inverseInertiaTensor[2];
    body[0]->getInertiaTensorWorld(&inverseInertiaTensor[0]);
    if (body[1]) {
        body[1]->getInertiaTensorWorld(&inverseInertiaTensor[1]);
    }

 
    Vector3 impulseContact;
    if (friction == 0.0f) {
        impulseContact = calculateFrictionlessImpulse(inverseInertiaTensor);
    } else {
        impulseContact = calculateFrictionImpulse(inverseInertiaTensor);
    }

    // 3. Convert impulse to World Space
    Vector3 impulseWorld = contactToWorld * impulseContact;

 
    velocityChange[0] = impulseWorld * body[0]->getInverseMass();
    rotationChange[0] = inverseInertiaTensor[0] * (relativeContactPosition[0] ^ impulseWorld);

    body[0]->addVelocity(velocityChange[0]);
    body[0]->addRotation(rotationChange[0]);

    if (body[1]) {
        Vector3 negImpulse = impulseWorld;
        negImpulse.invert(); 

        velocityChange[1] = negImpulse * body[1]->getInverseMass();
        rotationChange[1] = inverseInertiaTensor[1] * (relativeContactPosition[1] ^ negImpulse);

        body[1]->addVelocity(velocityChange[1]);
        body[1]->addRotation(rotationChange[1]);
    }
}

Vector3 Contact::calculateFrictionlessImpulse(Matrix3* inverseInertiaTensor) {
    Vector3 impulseContact;

    Vector3 torquePerUnitImpulse0 = relativeContactPosition[0] ^ contactNormal;
    Vector3 rotationPerUnitImpulse0 = inverseInertiaTensor[0] * torquePerUnitImpulse0;
    Vector3 velocityPerUnitImpulse0 = rotationPerUnitImpulse0 ^ relativeContactPosition[0];

    real deltaVelocity = velocityPerUnitImpulse0 * contactNormal;
    deltaVelocity += body[0]->getInverseMass();

    if (body[1]) {
        Vector3 torquePerUnitImpulse1 = relativeContactPosition[1] ^ contactNormal;
        Vector3 rotationPerUnitImpulse1 = inverseInertiaTensor[1] * torquePerUnitImpulse1;
        Vector3 velocityPerUnitImpulse1 = rotationPerUnitImpulse1 ^ relativeContactPosition[1];

        deltaVelocity += velocityPerUnitImpulse1 * contactNormal;
        deltaVelocity += body[1]->getInverseMass();
    }

    if (deltaVelocity == 0) return Vector3(0, 0, 0);

    impulseContact.x = desiredDeltaVelocity / deltaVelocity;
    impulseContact.y = 0;
    impulseContact.z = 0;

    return impulseContact;
}

Vector3 Contact::calculateFrictionImpulse(Matrix3* inverseInertiaTensor) {
    // 1. Build the matrix
    Matrix3 impulseToVelocity;

    for (unsigned i = 0; i < 3; i++) {
        Vector3 impulseContact(0, 0, 0);
        if (i == 0) impulseContact.x = 1.0f;
        if (i == 1) impulseContact.y = 1.0f;
        if (i == 2) impulseContact.z = 1.0f;

        Vector3 impulseWorld = contactToWorld * impulseContact;

        Vector3 torque0 = relativeContactPosition[0] ^ impulseWorld;
        Vector3 rotChange0 = inverseInertiaTensor[0] * torque0;
        Vector3 velChangeWorld = (rotChange0 ^ relativeContactPosition[0]) + (impulseWorld * body[0]->getInverseMass());

        if (body[1]) {
            Vector3 negImpulse = impulseWorld;
            negImpulse.invert();
            Vector3 torque1 = relativeContactPosition[1] ^ negImpulse;
            Vector3 rotChange1 = inverseInertiaTensor[1] * torque1;
            velChangeWorld += (rotChange1 ^ relativeContactPosition[1]) + (negImpulse * body[1]->getInverseMass());
        }

        Vector3 velChangeContact = contactToWorld.transformTranspose(velChangeWorld);

        impulseToVelocity.data[i] = velChangeContact.x;
        impulseToVelocity.data[i + 3] = velChangeContact.y;
        impulseToVelocity.data[i + 6] = velChangeContact.z;
    }

   
   
    Matrix3 velocityToImpulse = impulseToVelocity;
    velocityToImpulse.invert();


    Vector3 velKill(desiredDeltaVelocity, -contactVelocity.y, -contactVelocity.z);

    
    Vector3 impulseContact = velocityToImpulse * velKill;

    real planarImpulse = std::sqrt(impulseContact.y * impulseContact.y + impulseContact.z * impulseContact.z);

    if (planarImpulse > impulseContact.x * friction) {
        
        impulseContact.y /= planarImpulse;
        impulseContact.z /= planarImpulse;

        
        impulseContact.x = impulseToVelocity.data[0] +
            impulseToVelocity.data[1] * friction * impulseContact.y +
            impulseToVelocity.data[2] * friction * impulseContact.z;

        impulseContact.x = desiredDeltaVelocity / impulseContact.x;

        impulseContact.y *= friction * impulseContact.x;
        impulseContact.z *= friction * impulseContact.x;
    }

    return impulseContact;
}