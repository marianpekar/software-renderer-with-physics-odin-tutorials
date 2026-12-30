package main

import "core:math"

RigidBody :: struct {
    force: Vector3,
    velocity: Vector3,
    torque: Vector3,
    angularVelocity: Vector3,
    isStatic: bool,
    isMovingBySupport: bool,
    isPushed: bool,
    bounciness: f32,
    friction: f32,
    mass: f32,
    massInverse: f32,
}

AddForceAtPoint :: proc(model: ^Model, force: Vector3, contactPoint: Vector3) {
    rb, has_rb := &model.rigidBody.(RigidBody)
    if !has_rb do return

    rb.force += force
    rb.isPushed = true

    r := contactPoint - model.translation
    torque := Vector3CrossProduct(r, force)
    rb.torque += torque
}

ApplyPhysics :: proc(models: []Model, deltaTime: f32) {
    for &model in models {
        rb, has_rb := model.rigidBody.?
        if !has_rb || rb.isStatic do continue

        ApplyGravity(&model, models, deltaTime)
        IntegrateLinearForce(&model, deltaTime)
        IntegrateTorque(&model, deltaTime)
    }
}

ApplyGravity :: proc(model: ^Model, models: []Model, deltaTime: f32) {
    isGrounded := false

    for &other in models {
        if &other == model do continue

        model.translation.y -= GROUND_PROBE_DIST
        probe := GetCollisionResult(model, &other)
        model.translation.y += GROUND_PROBE_DIST

        if probe.hit {
            isSupportedByOther := Vector3DotProduct(probe.normal, WORLD_UP) < -SUPPORT_NORMAL_THRESHOLD
            if HasBoxCollider(model) && isSupportedByOther {
                ApplyFriction(model, other)
                ApplyStabilization(model, probe.normal)
                
                if HasBoxCollider(&other) {
                    overhang := GetOverhang(model, other)

                    surfaceAngle := math.acos(abs(Vector3DotProduct(probe.normal, WORLD_UP)))
                    if overhang.x <= 1e-6 && overhang.y <= 1e-6 && surfaceAngle < SLIDE_ANGLE_THRESHOLD {
                        isGrounded = true
                    }

                    if overhang.x > 0 || overhang.y > 0 {
                        ApplyTipping(model, probe.contactPoint, overhang)
                    }
                }
                break
            }
            if HasSphereCollider(model) && Vector3DotProduct(probe.normal, WORLD_UP) < -1e-3 {
                if HasBoxCollider(&other) {
                    overhang := GetOverhang(model, other)
                    surfaceAngle := math.acos(min(abs(Vector3DotProduct(probe.normal, WORLD_UP)), 1))
                    if overhang.x <= 1e-6 && overhang.y <= 1e-6 && surfaceAngle < SLIDE_ANGLE_THRESHOLD {
                        isGrounded = true
                        break
                    }
                }
                ApplySphereTipping(model, probe.normal, deltaTime)
                break
            }
        }
        
    }

    rb := &model.rigidBody.(RigidBody)
    if !isGrounded {
        rb.velocity += GRAVITY * deltaTime
    }

    if HasSphereCollider(model) {
        ApplyRolling(model)
    }
}

ApplyFriction :: proc(model: ^Model, other: Model) {
    rbo, has_rbo := other.rigidBody.?
    avgFriction := (model.rigidBody.?.friction + rbo.friction) * 0.5 if has_rbo else (model.rigidBody.?.friction + 1.0) * 0.5

    rb := &model.rigidBody.(RigidBody)
    rb.force.x *= avgFriction
    rb.force.z *= avgFriction
}

ApplyStabilization :: proc(model: ^Model, normal: Vector3) {
    closestUp  := FindClosestUpAxis(model.rotationMatrix, normal)
    correction := Vector3CrossProduct(closestUp, normal)
    rb := &model.rigidBody.(RigidBody)
    rb.torque += correction * rb.mass * STABILIZATION_STRENGTH

    FindClosestUpAxis :: proc(rotationMatrix: Matrix4x4, referenceUp: Vector3) -> Vector3 {
        axes := GetAxesFromRotationMatrix(rotationMatrix)

        closestAxis := axes[0]
        closestDot := abs(Vector3DotProduct(axes[0], referenceUp))

        for i in 1..<3 {
            d := abs(Vector3DotProduct(axes[i], referenceUp))
            if d > closestDot {
                closestDot  = d
                closestAxis = axes[i]
            }
        }

        if Vector3DotProduct(closestAxis, referenceUp) < 0 {
            closestAxis = -closestAxis
        }

        return closestAxis
    }
}

ApplyTipping :: proc(model: ^Model, contactPoint: Vector3, overhang: Vector2) {
    rContact := model.translation - contactPoint
    gravTorque := Vector3CrossProduct(rContact, GRAVITY)
    gravTorque.xz -= overhang.xy
    rb := &model.rigidBody.(RigidBody)
    rb.torque += Vector3Normalize(gravTorque) * rb.mass * TIPPING_STRENGTH
}

ApplySphereTipping :: proc(model: ^Model, normal: Vector3, deltaTime: f32) {
    outward := Vector3{-normal.x, 0, -normal.z}
    if Vector3Length(outward) < 1e-3 do return

    rb := &model.rigidBody.(RigidBody)
    rb.velocity += outward * SPHERE_TIPPING_STRENGTH * deltaTime
}

ApplyRolling :: proc(model: ^Model) {
    rb := &model.rigidBody.(RigidBody)

    speed := Vector3Length(rb.velocity)
    if speed > MIN_VELOCITY && !rb.isMovingBySupport {
        axis := Vector3CrossProduct(WORLD_UP, rb.velocity / speed)
        radius := model.collider.(SphereCollider) * model.scale
        rb.angularVelocity = axis * (speed / radius)
    } else {
        rb.angularVelocity *= 0.1
    }   
}

GetOverhang :: proc(model: ^Model, other: Model) -> Vector2 {
    otherAxes := GetAxesFromRotationMatrix(other.rotationMatrix)
    center := model.translation - other.translation
    projX := abs(Vector3DotProduct(center, otherAxes[0]))
    projZ := abs(Vector3DotProduct(center, otherAxes[2]))
    halfX := other.collider.(BoxCollider).x * other.scale
    halfZ := other.collider.(BoxCollider).z * other.scale
    return { projX - halfX, projZ - halfZ }
}

IntegrateLinearForce :: proc(model: ^Model, deltaTime: f32) {
    rb := &model.rigidBody.(RigidBody)
    rb.velocity += rb.force * rb.massInverse * deltaTime
    rb.force = {}
    rb.velocity *= LINEAR_DRAG

    if Vector3Length(rb.velocity) < MIN_VELOCITY do return

    model.translation += rb.velocity * deltaTime
}

IntegrateTorque :: proc(model: ^Model, deltaTime: f32) {
    rb := &model.rigidBody.(RigidBody)
    rb.angularVelocity += rb.torque * rb.massInverse * deltaTime
    rb.torque = {}
    rb.angularVelocity *= ANGULAR_DRAG

    length := Vector3Length(rb.angularVelocity)
    if length < MIN_ANGULAR_VELOCITY do return

    axis := rb.angularVelocity / length
    angle := length * deltaTime
    delta := MakeRotationMatrixAxisAngle(axis, angle)
    model.rotationMatrix = Mat4Mul(delta, model.rotationMatrix)
}