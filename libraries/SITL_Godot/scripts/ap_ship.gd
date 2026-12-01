# Copyright (C) 2026 David Buzz
# SPDX-License-Identifier: GPL-3.0-or-later
# Part of ArduPilot and released under its licence: see COPYING.txt.

class_name ArduPilotShip
extends AnimatableBody3D # SITL's SIM_SHIP, riding the swell

const BEAM := 6.0 # (m)
const PAD := 5.0 # landing deck, square, at the stern (m)
const HULL_AFT := -2.5 # stern, from deck centre (m)
const HULL_BOW := 17.5 # bow tip: 20 m overall
const BOW_LENGTH := 4.5
const DRAFT := 1.4 # keel below waterline (m)
const ACCEL := 3.0 # SITL ShipSim's speed ramp (m/s^2)
const G := 9.81
const HEAVE := 0.15 # heavy hull: land detector wants under 0.2 m
const TILT := 0.4 # pitch, roll response to swell
const WAVES := [ # amplitude m, wavelength m, travelling towards deg, phase
    [0.35, 45.0, 20.0, 0.0],
    [0.15, 18.0, 55.0, 1.3],
    [0.07, 9.0, 340.0, 2.1],
]

var speed := 2.0 # SIM_SHIP_SPEED (m/s)
var radius := 200.0 # half SIM_SHIP_PSIZE (m)
var start := Vector3.ZERO # SIM_SHIP_OFS, world
var deck_y := 1.2 # deck height, world Y (m)
var wave_scale := 1.0
var fade_centre := Vector2.ZERO # waves die out at the shore
var fade_radius := 1.0e9
var _last := Transform3D() # previous pose, for velocity
var _last_t := -1.0
var _lin := Vector3.ZERO # (m/s), world
var _ang := Vector3.ZERO # (rad/s), world

func setup(ship_speed: float, diameter: float, at: Vector3, deck: float, water_y: float,
        waves: float, centre: Vector2, shore: float) -> void:
    speed = ship_speed
    radius = maxf(0.5 * diameter, 1.0)
    start = at
    deck_y = deck
    wave_scale = waves
    fade_centre = centre
    fade_radius = shore
    name = "ship"
    var mat := PhysicsMaterial.new()
    mat.friction = 1.5 # non-slip deck paint
    physics_material_override = mat
    _build(deck - water_y + DRAFT, water_y - deck)
    print("ship: %.1f m/s round a %.0f m circle, deck at %.1f m, swell x%.1f" % [
            speed, 2.0 * radius, deck_y, wave_scale])

func distance_at(t: float) -> float: # as ShipSim, from rest
    var ramp := speed / ACCEL
    if t < ramp:
        return 0.5 * ACCEL * t * t
    return 0.5 * speed * ramp + speed * (t - ramp)

func place(t: float) -> void: # pose at sim time t
    var turn := distance_at(t) / radius # clockwise from north, as ShipSim
    var at := start + Vector3(-radius * (1.0 - cos(turn)), 0, radius * sin(turn)) # east is -X
    var b := Basis(Vector3.UP, -turn)
    var bow := wave_height(at + b.z * (HULL_BOW - 2.5), t)
    var stern := wave_height(at + b.z * HULL_AFT, t)
    var port := wave_height(at + b.z * 6.0 + b.x * 0.5 * BEAM, t)
    var starboard := wave_height(at + b.z * 6.0 - b.x * 0.5 * BEAM, t)
    var heave := HEAVE * 0.25 * (bow + stern + port + starboard)
    var pitch := TILT * atan2(bow - stern, HULL_BOW - 2.5 - HULL_AFT) # hull smooths the swell
    var roll := TILT * atan2(port - starboard, BEAM)
    b = b * Basis(Vector3.RIGHT, -pitch) * Basis(Vector3.BACK, roll)
    var pose := Transform3D(b, at + Vector3(0, deck_y + heave, 0))
    if _last_t >= 0.0 and t > _last_t:
        var dt := t - _last_t
        _lin = (pose.origin - _last.origin) / dt
        var q := (pose.basis * _last.basis.inverse()).get_rotation_quaternion()
        _ang = q.get_axis() * q.get_angle() / dt if q.get_angle() > 1e-9 else Vector3.ZERO
    else:
        _lin = Vector3.ZERO # reset or first pose
        _ang = Vector3.ZERO
    _last = pose
    _last_t = t
    global_transform = pose

func deck_velocity_at(p: Vector3) -> Vector3: # for wheels resting on it
    return _lin + _ang.cross(p - _last.origin)

func on_net(p: Vector3) -> bool: # landing net covers the pad
    var l := _last.affine_inverse() * p
    return absf(l.x) <= 0.5 * PAD and absf(l.z) <= 0.5 * PAD

func wave_height(p: Vector3, t: float) -> float: # matches wave_glsl()
    var h := 0.0
    for w in WAVES:
        var k: float = TAU / w[1]
        var a := deg_to_rad(w[2])
        h += w[0] * sin(k * Vector2(-sin(a), cos(a)).dot(Vector2(p.x, p.z)) - sqrt(G * k) * t + w[3])
    var r := Vector2(p.x, p.z).distance_to(fade_centre)
    return h * wave_scale * (1.0 - smoothstep(0.75 * fade_radius, 0.95 * fade_radius, r))

static func wave_glsl() -> String: # height and gradient, for the water shader
    var body := ""
    for w in WAVES:
        var k: float = TAU / w[1]
        var a := deg_to_rad(w[2])
        body += ("    ph = %f * dot(p, vec2(%f, %f)) - %f * t + %f;\n" % [k, -sin(a), cos(a), sqrt(G * k), w[3]]
                + "    h += %f * sin(ph);\n    g += %f * cos(ph) * vec2(%f, %f);\n" % [w[0], w[0] * k, -sin(a), cos(a)])
    return "float wave(vec2 p, float t, out vec2 g) {\n    float h = 0.0;\n    float ph;\n    g = vec2(0.0);\n" + body + "    return h;\n}\n"

func _build(depth: float, waterline: float) -> void: # local: deck centre origin, +Z forward
    var hull_len := HULL_BOW - BOW_LENGTH - HULL_AFT
    var hull_z := HULL_AFT + 0.5 * hull_len
    var topsides := -waterline + 0.3 # navy down to just below waterline
    var hb := BoxShape3D.new()
    hb.size = Vector3(BEAM, depth, hull_len)
    _part(_box(Vector3(BEAM, topsides, hull_len)), Vector3(0, -0.5 * topsides, hull_z), Color(0.12, 0.16, 0.26))
    _part(_box(Vector3(BEAM - 0.02, depth - topsides, hull_len - 0.02)), Vector3(0, -topsides - 0.5 * (depth - topsides), hull_z),
            Color(0.55, 0.12, 0.1)) # antifouling red
    _shape(hb, Vector3(0, -0.5 * depth, hull_z))
    var bow := PrismMesh.new() # apex forward, extruded down
    bow.size = Vector3(BEAM, BOW_LENGTH, depth)
    var bmi := _part(bow, Vector3(0, -0.5 * depth, HULL_BOW - 0.5 * BOW_LENGTH), Color(0.12, 0.16, 0.26))
    bmi.rotation = Vector3(0.5 * PI, 0, 0)
    var bs := ConvexPolygonShape3D.new()
    var fz := HULL_BOW - BOW_LENGTH
    bs.points = PackedVector3Array([Vector3(0.5 * BEAM, 0, fz), Vector3(-0.5 * BEAM, 0, fz),
            Vector3(0.5 * BEAM, -depth, fz), Vector3(-0.5 * BEAM, -depth, fz),
            Vector3(0, 0, HULL_BOW), Vector3(0, -depth, HULL_BOW)])
    _shape(bs, Vector3.ZERO)

    _part(_box(Vector3(BEAM - 0.04, 0.04, hull_len - 0.04)), Vector3(0, 0.0, hull_z), Color(0.32, 0.35, 0.33)) # deck plate
    var yellow := Color(1.0, 0.8, 0.1)
    var e := 0.5 * PAD - 0.1
    for edge in [[Vector3(PAD, 0.02, 0.15), Vector3(0, 0, e)], [Vector3(PAD, 0.02, 0.15), Vector3(0, 0, -e)],
            [Vector3(0.15, 0.02, PAD), Vector3(e, 0, 0)], [Vector3(0.15, 0.02, PAD), Vector3(-e, 0, 0)]]:
        _part(_box(edge[0]), edge[1] + Vector3(0, 0.03, 0), yellow) # pad outline
    var ring := TorusMesh.new()
    ring.inner_radius = 1.55
    ring.outer_radius = 1.75
    var rmi := _part(ring, Vector3(0, 0.03, 0), yellow)
    rmi.scale = Vector3(1, 0.1, 1)
    var white := Color(0.95, 0.95, 0.95)
    for bar in [[Vector3(0.25, 0.02, 1.8), Vector3(0.55, 0.035, 0)], [Vector3(0.25, 0.02, 1.8), Vector3(-0.55, 0.035, 0)],
            [Vector3(1.1, 0.02, 0.25), Vector3(0, 0.035, 0)]]:
        _part(_box(bar[0]), bar[1], white) # the H
    var rope := Color(0.85, 0.75, 0.55)
    for i in 11: # landing net, 0.5 m mesh
        var o := -0.5 * PAD + 0.5 * i
        _part(_box(Vector3(0.04, 0.04, PAD)), Vector3(o, 0.06, 0), rope)
        _part(_box(Vector3(PAD, 0.04, 0.04)), Vector3(0, 0.06, o), rope)

    var cabin := Vector3(BEAM - 1.0, 3.0, 5.0) # superstructure ahead of pad
    var cz := 0.5 * PAD + 1.5 + 0.5 * cabin.z
    _solid(cabin, Vector3(0, 0.5 * cabin.y, cz), white)
    var bridge := Vector3(BEAM - 1.5, 1.6, 3.0)
    _solid(bridge, Vector3(0, cabin.y + 0.5 * bridge.y, cz + 0.5), white)
    _part(_box(bridge + Vector3(0.06, -1.0, 0.06)), Vector3(0, cabin.y + 0.9, cz + 0.5), Color(0.08, 0.1, 0.14)) # windows
    var mast_h := 5.0
    var mast_y := cabin.y + bridge.y + 0.5 * mast_h
    var ms := CylinderShape3D.new()
    ms.radius = 0.12
    ms.height = mast_h
    var mast := CylinderMesh.new()
    mast.top_radius = 0.08
    mast.bottom_radius = 0.12
    mast.height = mast_h
    _part(mast, Vector3(0, mast_y, cz + 1.0), Color(0.8, 0.8, 0.8))
    _shape(ms, Vector3(0, mast_y, cz + 1.0))
    _part(_box(Vector3(1.6, 0.1, 0.2)), Vector3(0, mast_y + 1.2, cz + 1.0), Color(0.2, 0.2, 0.2)) # radar

func _solid(size: Vector3, at: Vector3, colour: Color) -> void:
    var s := BoxShape3D.new()
    s.size = size
    _part(_box(size), at, colour)
    _shape(s, at)

func _shape(s: Shape3D, at: Vector3) -> void:
    var cs := CollisionShape3D.new()
    cs.shape = s
    cs.position = at
    add_child(cs)

func _part(mesh: Mesh, at: Vector3, colour: Color) -> MeshInstance3D:
    var mat := StandardMaterial3D.new()
    mat.albedo_color = colour
    var mi := MeshInstance3D.new()
    mi.mesh = mesh
    mi.position = at
    mi.material_override = mat
    add_child(mi)
    return mi

func _box(size: Vector3) -> BoxMesh:
    var box := BoxMesh.new()
    box.size = size
    return box
