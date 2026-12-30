
package main

import "core:math"
import "core:slice"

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

Contact :: struct {
    a, b: ^Model,
    normal: Vector3,
    isOverlapping: bool
}

ResolveCollisions :: proc(models: []Model) {
    context.allocator = context.temp_allocator

    bounds := GetWorldAABB(models)
    octree := MakeOctree(bounds)
    for i in 0..<len(models) {
        OctreeInsert(&octree, i, GetModelAABB(&models[i]), models)
    }

    for &model in models {
        rb, has_rb := &model.rigidBody.(RigidBody)
        if has_rb do rb.isMovingBySupport = false
    }

    pairs := OctreeGetCandidatePairs(&octree)
    context.user_ptr = raw_data(models)
    slice.sort_by(pairs, proc(p, q: [2]int) -> bool {
        models := cast([^]Model)context.user_ptr
        lowestP := min(models[p[0]].translation.y, models[p[1]].translation.y)
        lowestQ := min(models[q[0]].translation.y, models[q[1]].translation.y)
        return lowestP < lowestQ
    })

    contacts := make([dynamic]Contact)
    for pair in pairs {
        a := &models[pair[0]]
        b := &models[pair[1]]

        if a.collider == nil || b.collider == nil do continue

        rba, has_rba := a.rigidBody.?
        rbb, has_rbb := b.rigidBody.?
        if (!has_rba || rba.isStatic) && (!has_rbb || rbb.isStatic) do continue

        result := GetCollisionResult(a, b)
        if result.hit {
            Correct(a, b, result)
            append(&contacts, Contact{a, b, result.normal, true})
        } else {
            upper := a if a.translation.y > b.translation.y else b
            upper.translation.y -= GROUND_PROBE_DIST
            probe := GetCollisionResult(a, b)
            upper.translation.y += GROUND_PROBE_DIST
            if probe.hit do append(&contacts, Contact{a, b, probe.normal, false})
        }
    }

    for _ in 0..<PUSH_ITERATIONS {
        for c in contacts {
            if c.isOverlapping do Push(c.a, c.b, c.normal)
        }
    }

    for c in contacts {
        MoveStack(c.a, c.b, c.normal)   
    } 

    free_all(context.temp_allocator)

    Correct :: proc(a, b: ^Model, result: CollisionResult) {
        correction := result.normal * max(result.depth, 0.0)
        invA := GetInverseMass(a)
        invB := GetInverseMass(b)

        a.translation -= correction * (invA / (invA + invB))
        b.translation += correction * (invB / (invA + invB))
    }

    Push :: proc(a, b: ^Model, normal: Vector3) {
        rba, has_rba := &a.rigidBody.(RigidBody)
        rbb, has_rbb := &b.rigidBody.(RigidBody)
        invA, invB := GetInverseMass(a), GetInverseMass(b)

        velocityA := rba.velocity if invA > 0 else Vector3{}
        velocityB := rbb.velocity if invB > 0 else Vector3{}

        approach := Vector3DotProduct(velocityB - velocityA, normal)
        if approach >= 0 do return

        bounciness: f32 = 1.0
        if -approach > RESTING_VELOCITY {
            if invA > 0 && invB > 0 do bounciness = (rba.bounciness + rbb.bounciness) * 0.5
            else do bounciness = rba.bounciness if invA > 0 else rbb.bounciness
        }

        impulse := normal * (-approach * bounciness / (invA + invB))
        if invA > 0 do rba.velocity -= impulse * invA
        if invB > 0 do rbb.velocity += impulse * invB
    }

    MoveStack :: proc(a, b: ^Model, normal: Vector3) {
        isABottom := Vector3DotProduct(normal, WORLD_UP) > 0
        support := a if isABottom else b
        resting := b if isABottom else a
        up := normal if isABottom else -normal

        if Vector3DotProduct(up, WORLD_UP) < SUPPORT_NORMAL_THRESHOLD do return
        if GetInverseMass(support) == 0 || GetInverseMass(resting) == 0 do return

        rbs := &support.rigidBody.(RigidBody)
        rbr := &resting.rigidBody.(RigidBody)
        if rbr.isPushed do return

        if HasBoxCollider(support) {
            overhang := GetOverhang(resting, support^)
            if overhang.x > 0 || overhang.y > 0 do return
        }

        spin := up * Vector3DotProduct(rbs.angularVelocity, up)
        r := resting.translation - support.translation
        surfaceVelocity := rbs.velocity + Vector3CrossProduct(spin, r)
        if Vector3Length(surfaceVelocity) < MIN_VELOCITY && Vector3Length(spin) < MIN_VELOCITY do return

        relative := surfaceVelocity - rbr.velocity
        relativeTan := relative - up * Vector3DotProduct(relative, up)

        grip := math.clamp((rbs.friction + rbr.friction) * 0.5, 0.0, 1.0)
        impulse := relativeTan * grip / (rbs.massInverse + rbr.massInverse)
        rbr.velocity += impulse * rbr.massInverse
        rbs.velocity -= impulse * rbs.massInverse

        restingSpin := up * Vector3DotProduct(rbr.angularVelocity, up)
        rbr.angularVelocity += (spin - restingSpin) * grip

        rbr.isMovingBySupport = true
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