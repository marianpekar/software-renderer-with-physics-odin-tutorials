
package main

import "core:math"

BoxCollider :: Vector3
SphereCollider :: f32

Collider :: union {
    BoxCollider,
    SphereCollider
}

CollisionResult :: struct {
    hit: bool,
    normal: Vector3,
    depth: f32,
    contactPoint: Vector3
}

ResolveCollisions :: proc(models: []Model) {
    for i in 0..<len(models) {
        for j in i + 1..<len(models) {
            a := &models[i]
            b := &models[j]
            
            rba, has_rba := a.rigidBody.?
            rbb, has_rbb := b.rigidBody.?
            if (!has_rba || rba.isStatic) && (!has_rbb || rbb.isStatic) do continue

            result := GetCollisionResult(a, b)

            if result.hit {
                Correct(a, b, result)
                Push(a, result.normal)
            }
        }
    }

    Correct :: proc(a, b: ^Model, result: CollisionResult) {
        correction := result.normal * max(result.depth, 0.0)

        rba, has_rba := a.rigidBody.?
        rbb, has_rbb := b.rigidBody.?

        if (has_rba && !a.rigidBody.?.isStatic) && (has_rbb && !b.rigidBody.?.isStatic) {
            a.translation -= correction * 0.5
            b.translation += correction * 0.5
        } else if !has_rba || !a.rigidBody.?.isStatic {
            a.translation -= correction
        } else if !has_rbb || !b.rigidBody.?.isStatic {
            b.translation += correction
        }
    }

    Push :: proc(model: ^Model, normal: Vector3) {
        rb, has_rb := &model.rigidBody.(RigidBody)
        if !has_rb || rb.isStatic do return
        
        rb.velocity -= Vector3DotProduct(rb.velocity, normal) * normal * rb.bounciness
    }
}

GetCollisionResult :: proc(a, b: ^Model) -> CollisionResult {
    if HasBoxCollider(a) {
        if    HasBoxCollider(b) do return    BoxBox(a, b)
        if HasSphereCollider(b) do return BoxSphere(a, b, false)
    }

    if HasSphereCollider(a) {
        if    HasBoxCollider(b) do return    BoxSphere(b, a, true)
        if HasSphereCollider(b) do return SphereSphere(a, b)
    }
    return {}

    BoxBox :: proc(a, b: ^Model) -> CollisionResult {
        axesA := GetAxesFromRotationMatrix(a.rotationMatrix)
        axesB := GetAxesFromRotationMatrix(b.rotationMatrix)

        colliderA := a.collider.(BoxCollider) * a.scale
        colliderB := b.collider.(BoxCollider) * b.scale

        axes: [15]Vector3
        axes[0] = axesA[0]
        axes[1] = axesA[1]
        axes[2] = axesA[2]
        axes[3] = axesB[0]
        axes[4] = axesB[1]
        axes[5] = axesB[2]

        idx := 6
        for i in 0..<3 {
            for j in 0..<3 {
                axes[idx] = Vector3CrossProduct(axesA[i], axesB[j])
                idx += 1
            }
        }

        direction := b.translation - a.translation
        
        minDepth: f32 = max(f32)
        minNormal: Vector3

        for axis in axes {
            if Vector3Length(axis) < 1e-6 do continue

            normalizedAxis := Vector3Normalize(axis)

            radiusA := ProjectRadius(colliderA, axesA, normalizedAxis)
            radiusB := ProjectRadius(colliderB, axesB, normalizedAxis)

            projection := abs(Vector3DotProduct(direction, normalizedAxis))
            overlap    := radiusA + radiusB - projection

            if overlap <= 0 do return CollisionResult{hit = false}

            if overlap < minDepth {
                minDepth  = overlap
                minNormal = normalizedAxis
            }
        }

        cA := FindClosestPoint(b.translation, a.translation, axesA, colliderA)
        cB := FindClosestPoint(a.translation, b.translation, axesB, colliderB)

        return CollisionResult{
            hit = true, 
            normal = -minNormal if Vector3DotProduct(direction, minNormal) < 0 else minNormal, 
            depth = minDepth,
            contactPoint = (cA + cB) * 0.5
        }

        ProjectRadius :: proc(collider: BoxCollider, axes: [3]Vector3, axis: Vector3) -> f32 {
            return collider.x * abs(Vector3DotProduct(axes[0], axis)) +
                   collider.y * abs(Vector3DotProduct(axes[1], axis)) +
                   collider.z * abs(Vector3DotProduct(axes[2], axis))
        }

        FindClosestPoint :: proc(point: Vector3, center: Vector3, axes: [3]Vector3, size: Vector3) -> Vector3 {
            d := point - center
            result := center

            for i in 0..<3 {
                dist := Vector3DotProduct(d, axes[i])
                dist = math.clamp(dist, -size[i], size[i])
                result += axes[i] * dist
            }

            return result
        }
    }

    BoxSphere :: proc(a, b: ^Model, flipNormal: bool) -> CollisionResult {
        axes := GetAxesFromRotationMatrix(a.rotationMatrix)
        boxSize := a.collider.(BoxCollider) * a.scale
        sphereRadius := b.collider.(SphereCollider) * b.scale
        dirAB := b.translation - a.translation
        
        closestPoint := a.translation
        for i in 0..<3 {
            dist := Vector3DotProduct(dirAB, axes[i])
            dist = math.clamp(dist, -boxSize[i], boxSize[i])
            closestPoint += axes[i] * dist
        }

        dirClosestPointToB := b.translation - closestPoint
        dist := Vector3Length(dirClosestPointToB)

        if dist >= sphereRadius do return CollisionResult{hit = false}

        normal := WORLD_UP
        if dist > 1e-6 {
            normal = dirClosestPointToB / dist
        }

        return CollisionResult{
            hit = true,
            normal = -normal if flipNormal else normal,
            depth = sphereRadius - dist,
            contactPoint = closestPoint,
        }
    }

    SphereSphere :: proc(a, b: ^Model) -> CollisionResult {
        radiusA := a.collider.(SphereCollider) * a.scale
        radiusB := b.collider.(SphereCollider) * b.scale
        diff := b.translation - a.translation
        dist := Vector3Length(diff)
        sum := radiusA + radiusB

        if dist >= sum do return CollisionResult{hit = false}

        normal := WORLD_UP
        if dist > 1e-6 {
            normal = diff / dist
        }

        return CollisionResult{
            hit = true,
            normal = normal,
            depth = sum - dist,
            contactPoint = a.translation + normal * radiusA,
        }
    }
}