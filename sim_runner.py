#!/usr/bin/env python3
"""
OpenRocket simulation & motor query runner via orhelper.

Usage:
  1. List detected mount & compatible motors (JSON output):
     python3 sim_runner.py --list-motors "$OPENROCKET_JAR" "/path/to/rocket.ork"

  2. Run simulation with chosen motor (JSON output):
     python3 sim_runner.py --run "$OPENROCKET_JAR" "/path/to/rocket.ork" LAT LON WIND_MS WIND_DIR_DEG TEMP_C PRESSURE_HPA "MOTOR_NAME" [IGNITION_EVENT]
"""

import json
import math
import os
import struct
import sys
import tempfile
import jpype
import orhelper
from orhelper import FlightDataType as F

#-------------------------------------------------------------
def log(msg):
    sys.stderr.write(f"[DEBUG] {msg}\n")
    sys.stderr.flush()

#-------------------------------------------------------------
def json_number(value):
    number = float(value)
    return number if math.isfinite(number) else None

#-------------------------------------------------------------
def get_all_components(component):
    comps = [component]
    for i in range(component.getChildCount()):
        comps.extend(get_all_components(component.getChild(i)))
    return comps

#Finds the primary motor mount in the rocket design
def find_motor_mount(rocket):
    """Locates the primary motor mount in the rocket design."""
    all_comps = get_all_components(rocket)

    # First check explicitly flagged motor mounts
    for comp in all_comps:
        if hasattr(comp, "isMotorMount") and comp.isMotorMount():
            return comp

    # Fallback to components with motor mount diameter properties
    for comp in all_comps:
        if hasattr(comp, "getMotorMountDiameter") and comp.getMotorMountDiameter() > 0:
            return comp

    return None

# fetches the OpenRocket motor database via JPype
def get_motor_database():
    """Retrieves OpenRocket's internal motor database through JPype."""
    try:
        Application = jpype.JClass("net.sf.openrocket.startup.Application")
        if hasattr(Application, "getInjector"):
            injector = Application.getInjector()
            MotorDatabase = jpype.JClass("net.sf.openrocket.database.motor.MotorDatabase")
            return injector.getInstance(MotorDatabase)
    except Exception:
        pass

    try:
        Databases = jpype.JClass("net.sf.openrocket.database.Databases")
        for method_name in ["findMotorDatabase", "getMotorDatabase", "getDatabase"]:
            if hasattr(Databases, method_name):
                return getattr(Databases, method_name)()
    except Exception:
        pass

    raise RuntimeError("Unable to acquire OpenRocket MotorDatabase instance.")

# extracts all motors from the OpenRocket motor database, flattening any motor sets into a single list
def extract_all_motors(db):
    """Flattens Java MotorDatabase collections into a Python list."""
    motors = []
    if hasattr(db, "getMotors"):
        m_list = db.getMotors()
        for i in range(m_list.size()):
            motors.append(m_list.get(i))
    elif hasattr(db, "getMotorSets"):
        sets = db.getMotorSets()
        for i in range(sets.size()):
            m_set = sets.get(i)
            if hasattr(m_set, "getMotors"):
                m_list = m_set.getMotors()
                for j in range(m_list.size()):
                    motors.append(m_list.get(j))
            else:
                motors.append(m_set)
    return motors

#gets the ignition event enum value for a given event name, compatible across OpenRocket versions
def get_ignition_event(event_name):
    """Resolves ignition event enum across OpenRocket versions."""
    class_paths = [
        "net.sf.openrocket.motor.IgnitionEvent",
        "net.sf.openrocket.rocket.FlightEvent",
        "net.sf.openrocket.motor.Motor$IgnitionEvent",
    ]
    for path in class_paths:
        try:
            enum_class = jpype.JClass(path)
            if hasattr(enum_class, event_name):
                return getattr(enum_class, event_name)
            elif hasattr(enum_class, "AUTOMATIC"):
                return getattr(enum_class, "AUTOMATIC")
        except Exception:
            continue
    return None

#adds motor config to the simulation's flight configuration, handling ignition event and ejection delay
def apply_motor_to_sim(
    sim, rocket, mount, motor=None, ignition_event_str=None, ejection_delay=None
):
    """Binds motor instance and ignition event to the simulation's FlightConfiguration."""
    options = sim.getOptions()

    flight_config = (
        sim.getActiveConfiguration()
        if hasattr(sim, "getActiveConfiguration")
        else None
    )
    config_id = flight_config.getId() if flight_config is not None else None
    for method in ["getMotorConfigurationID", "getFlightConfigurationID"]:
        if config_id is None and hasattr(options, method):
            config_id = getattr(options, method)()
            if config_id is not None:
                break

    if config_id is None and hasattr(rocket, "getDefaultFlightConfigurationID"):
        config_id = rocket.getDefaultFlightConfigurationID()

    if flight_config is None and config_id is not None:
        flight_config = rocket.getFlightConfiguration(config_id)

    if flight_config is None and hasattr(rocket, "getFlightConfigurations"):
        configs = rocket.getFlightConfigurations()
        if configs and configs.size() > 0:
            flight_config = configs.get(0)

    if flight_config is None:
        log("ERROR: Could not find valid FlightConfiguration.")
        return

    MotorConfiguration = jpype.JClass("net.sf.openrocket.motor.MotorConfiguration")
    config_id = flight_config.getId()
    existing_motor_config = mount.getMotorConfig(config_id)
    motor_config = MotorConfiguration(mount, config_id, existing_motor_config)
    if motor is not None:
        motor_config.setMotor(motor)
    if ignition_event_str is not None:
        event = get_ignition_event(ignition_event_str) or get_ignition_event("AUTOMATIC")
        if event is not None:
            motor_config.setIgnitionEvent(event)
    if ejection_delay is not None:
        motor_config.setEjectionDelay(ejection_delay)
    if not motor_config.hasMotor():
        raise RuntimeError("Cannot set an ejection delay because this configuration has no motor.")

    mount.setMotorConfig(motor_config, config_id)
    flight_config.addMotor(motor_config)


def create_custom_motor(template, curve, metadata=None):
    """Build a custom motor through OpenRocket's RASP loader."""
    if not isinstance(curve, list) or not 2 <= len(curve) <= 200:
        raise ValueError("A custom thrust curve must contain between 2 and 200 points.")

    points = []
    for point in curve:
        if not isinstance(point, list) or len(point) != 2:
            raise ValueError("Each thrust curve point must contain time and thrust.")
        time, thrust = map(float, point)
        if not math.isfinite(time) or not math.isfinite(thrust) or time < 0 or time > 600 or thrust < 0 or thrust > 200000:
            raise ValueError("Curve times must be 0-600 seconds and thrust must be 0-200000 N.")
        points.append((time, thrust))
    if points[0][0] != 0 or any(current[0] <= previous[0] for previous, current in zip(points, points[1:])):
        raise ValueError("Curve time must start at 0 seconds and increase strictly.")
    if not any(thrust > 0 for _, thrust in points):
        raise ValueError("A custom thrust curve must include positive thrust.")

    metadata = metadata or {}

    def template_value(key, getter, scale=1.0):
        value = metadata.get(key)
        if value is not None:
            return float(value)
        if template is None:
            raise ValueError(f"Custom motor {key.replace('_', ' ')} is required when no catalog motor is selected.")
        return float(getter()) * scale

    diameter_mm = template_value("diameter_mm", template.getDiameter if template is not None else None, 1000.0)
    length_mm = template_value("length_mm", template.getLength if template is not None else None, 1000.0)
    loaded_mass = template_value("mass_kg", template.getLaunchMass if template is not None else None)
    propellant_mass = template_value("propellant_mass_kg", template.getPropellantMass if template is not None else None)
    if diameter_mm <= 0 or diameter_mm > 500 or length_mm <= 0 or length_mm > 5000:
        raise ValueError("Custom motor diameter or length is outside its valid range.")
    if loaded_mass <= 0 or loaded_mass > 10000 or propellant_mass < 0 or propellant_mass >= loaded_mass:
        raise ValueError("Custom motor masses must be valid, and propellant mass must be less than loaded mass.")

    designation = str(metadata.get("designation") or ("CUSTOM-" + str(template.getDesignation()) if template is not None else "CUSTOM")).strip()
    manufacturer = str(metadata.get("manufacturer") or (template.getManufacturer().getDisplayName() if template is not None else "Custom")).strip()
    delays = str(metadata.get("delays") or "").strip()
    if not delays and template is not None:
        template_delays = [float(delay) for delay in template.getStandardDelays()]
        delays = "P" if not template_delays or any(math.isinf(delay) for delay in template_delays) else "-".join(format(delay, ".10g") for delay in template_delays)
    delays = delays or "P"
    if not designation or any(character.isspace() for character in designation) or not manufacturer or any(character in "\r\n" for character in manufacturer):
        raise ValueError("Custom motor designation or manufacturer is invalid.")
    if not (delays.upper() == "P" or all(part.replace(".", "", 1).isdigit() for part in delays.split("-"))):
        raise ValueError("Standard delays must be P or hyphen-separated seconds.")

    rasp_lines = [
        f"{designation} {diameter_mm:.10g} {length_mm:.10g} {delays} {propellant_mass:.10g} {loaded_mass:.10g} {manufacturer}"
    ]
    rasp_lines.extend(f"{time:.10g} {thrust:.10g}" for time, thrust in points)
    loader = jpype.JClass("net.sf.openrocket.file.motor.RASPMotorLoader")()
    reader = jpype.JClass("java.io.StringReader")( "\n".join(rasp_lines) + "\n")
    builders = loader.load(reader, "custom.eng")
    if builders.size() != 1:
        raise RuntimeError("OpenRocket did not find exactly one motor in the custom curve.")
    return builders.get(0).build()

#object to GLB converter, adapted from OpenRocket's OBJ export
def obj_to_glb(obj_path, glb_path):
    vertices = []
    normals = []
    groups = {}
    material_name = "Rocket"

    def resolve_index(value, length):
        index = int(value)
        return index - 1 if index > 0 else length + index

    with open(obj_path, encoding="utf-8") as obj_file:
        for line in obj_file:
            fields = line.split()
            if not fields:
                continue
            if fields[0] == "v":
                vertices.append(tuple(map(float, fields[1:4])))
            elif fields[0] == "vn":
                normals.append(tuple(map(float, fields[1:4])))
            elif fields[0] == "usemtl":
                material_name = fields[1] if len(fields) > 1 else "Rocket"
            elif fields[0] == "f":
                face = []
                for corner in fields[1:]:
                    indices = corner.split("/")
                    vertex_index = resolve_index(indices[0], len(vertices))
                    normal_index = (
                        resolve_index(indices[2], len(normals))
                        if len(indices) > 2 and indices[2]
                        else -1
                    )
                    face.append((vertex_index, normal_index))
                for index in range(1, len(face) - 1):
                    groups.setdefault(material_name, []).append(
                        (face[0], face[index], face[index + 1])
                    )

    if not vertices or not groups:
        raise RuntimeError("OpenRocket OBJ export did not contain any rocket geometry.")

    binary = bytearray()
    buffer_views = []
    accessors = []
    materials = []
    primitives = []
# adds a buffer view to the GLB binary data and returns its index
    def add_buffer_view(data, target):
        while len(binary) % 4:
            binary.append(0)
        offset = len(binary)
        binary.extend(data)
        buffer_views.append(
            {"buffer": 0, "byteOffset": offset, "byteLength": len(data), "target": target}
        )
        return len(buffer_views) - 1

    def add_accessor(view_index, component_type, count, accessor_type, **extra):
        accessors.append(
            {
                "bufferView": view_index,
                "componentType": component_type,
                "count": count,
                "type": accessor_type,
                **extra,
            }
        )
        return len(accessors) - 1
#colors of parts for GLB
    def part_color(name, index):
        name = name.lower()
        if "nose" in name or "body" in name:
            return [0.86, 0.89, 0.91, 1.0]
        if "fin" in name or "freeform" in name:
            return [0.88, 0.24, 0.12, 1.0]
        if "streamer" in name or "parachute" in name:
            return [0.96, 0.48, 0.12, 1.0]
        if "rail" in name or "engine" in name or "mass" in name:
            return [0.19, 0.22, 0.24, 1.0]
        return [0.86, 0.89, 0.91, 1.0] if index % 2 == 0 else [0.88, 0.24, 0.12, 1.0]
#3D geometry processing for GLB export
    for group_index, (name, triangles) in enumerate(groups.items()):
        vertex_map = {}
        part_positions = []
        part_normals = []
        indices = []
        missing_normals = []

        for triangle in triangles:
            for vertex_index, normal_index in triangle:
                key = (vertex_index, normal_index)
                if key not in vertex_map:
                    x, y, z = vertices[vertex_index]
                    vertex_map[key] = len(part_positions) // 3
                    part_positions.extend((x, z, -y))
                    if 0 <= normal_index < len(normals):
                        nx, ny, nz = normals[normal_index]
                        part_normals.extend((nx, nz, -ny))
                        missing_normals.append(False)
                    else:
                        part_normals.extend((0.0, 0.0, 0.0))
                        missing_normals.append(True)
                indices.append(vertex_map[key])

        if any(missing_normals):
            accumulated = [[0.0, 0.0, 0.0] for _ in missing_normals]
            for offset in range(0, len(indices), 3):
                ia, ib, ic = indices[offset : offset + 3]
                a = part_positions[ia * 3 : ia * 3 + 3]
                b = part_positions[ib * 3 : ib * 3 + 3]
                c = part_positions[ic * 3 : ic * 3 + 3]
                ab = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
                ac = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
                face_normal = (
                    ab[1] * ac[2] - ab[2] * ac[1],
                    ab[2] * ac[0] - ab[0] * ac[2],
                    ab[0] * ac[1] - ab[1] * ac[0],
                )
                for vertex in (ia, ib, ic):
                    for axis in range(3):
                        accumulated[vertex][axis] += face_normal[axis]
            for vertex, missing in enumerate(missing_normals):
                if missing:
                    normal = accumulated[vertex]
                    length = math.sqrt(sum(component * component for component in normal)) or 1.0
                    part_normals[vertex * 3 : vertex * 3 + 3] = [
                        component / length for component in normal
                    ]

        positions = struct.pack(f"<{len(part_positions)}f", *part_positions)
        normals_data = struct.pack(f"<{len(part_normals)}f", *part_normals)
        indices_data = struct.pack(f"<{len(indices)}I", *indices)
        position_view = add_buffer_view(positions, 34962)
        normal_view = add_buffer_view(normals_data, 34962)
        index_view = add_buffer_view(indices_data, 34963)

        part_vertices = [part_positions[i : i + 3] for i in range(0, len(part_positions), 3)]
        position_accessor = add_accessor(
            position_view,
            5126,
            len(part_vertices),
            "VEC3",
            min=[min(vertex[axis] for vertex in part_vertices) for axis in range(3)],
            max=[max(vertex[axis] for vertex in part_vertices) for axis in range(3)],
        )
        normal_accessor = add_accessor(normal_view, 5126, len(part_vertices), "VEC3")
        index_accessor = add_accessor(index_view, 5125, len(indices), "SCALAR")

        materials.append(
            {
                "name": name,
                "pbrMetallicRoughness": {
                    "baseColorFactor": part_color(name, group_index),
                    "metallicFactor": 0.0,
                    "roughnessFactor": 0.72,
                },
            }
        )
        primitives.append(
            {
                "attributes": {"POSITION": position_accessor, "NORMAL": normal_accessor},
                "indices": index_accessor,
                "material": len(materials) - 1,
                "mode": 4,
            }
        )

    gltf = {
        "asset": {"version": "2.0", "generator": "OpenRocket Flight Viewer"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"mesh": 0, "name": "Rocket"}],
        "meshes": [{"name": "Rocket", "primitives": primitives}],
        "materials": materials,
        "buffers": [{"byteLength": len(binary)}],
        "bufferViews": buffer_views,
        "accessors": accessors,
    }
    json_chunk = json.dumps(gltf, separators=(",", ":")).encode("utf-8")
    json_chunk += b" " * ((4 - len(json_chunk) % 4) % 4)
    binary.extend(b"\0" * ((4 - len(binary) % 4) % 4))
    total_length = 12 + 8 + len(json_chunk) + 8 + len(binary)
    with open(glb_path, "wb") as glb_file:
        glb_file.write(struct.pack("<4sII", b"glTF", 2, total_length))
        glb_file.write(struct.pack("<II", len(json_chunk), 0x4E4F534A))
        glb_file.write(json_chunk)
        glb_file.write(struct.pack("<II", len(binary), 0x004E4942))
        glb_file.write(binary)

#finish the rocket model export by exporting to OBJ and converting to GLB
def export_rocket_model(rocket, glb_path):
    with tempfile.TemporaryDirectory() as export_dir:
        obj_path = os.path.join(export_dir, "rocket.obj")
        components = jpype.JClass("java.util.ArrayList")()
        components.add(rocket)
        options = jpype.JClass(
            "net.sf.openrocket.file.wavefrontobj.export.OBJExportOptions"
        )(rocket)
        options.setExportChildren(True)
        options.setExportMotors(True)
        options.setExportAppearance(True)
        options.setTriangulate(True)
        options.setExportAsSeparateFiles(False)
        exporter = jpype.JClass(
            "net.sf.openrocket.file.wavefrontobj.export.OBJExporterFactory"
        )(
            components,
            rocket.getSelectedConfiguration(),
            jpype.JClass("java.io.File")(obj_path),
            options,
            jpype.JClass("net.sf.openrocket.logging.WarningSet")(),
        )
        exporter.doExport()
        obj_to_glb(obj_path, glb_path)


def main():
    if len(sys.argv) < 4:
        print(
            json.dumps(
                {
                    "error": "Insufficient arguments. Usage: sim_runner.py [--list-motors|--run] openrocket.jar rocket.ork ..."
                }
            )
        )
        sys.exit(1)

    mode = sys.argv[1]
    jar = sys.argv[2]
    ork = sys.argv[3]

    with orhelper.OpenRocketInstance(jar, log_level="ERROR") as instance:
        orh = orhelper.Helper(instance)
        doc = orh.load_doc(ork)
        rocket = doc.getRocket()

        if mode == "--export-model":
            if len(sys.argv) < 5:
                raise RuntimeError("Usage: sim_runner.py --export-model openrocket.jar rocket.ork output.glb")
            export_rocket_model(rocket, sys.argv[4])
            return

        mount = find_motor_mount(rocket)

        # -------------------------------------------------------------
        # MODE 1: LIST COMPATIBLE MOTORS FOR DETECTED MOUNT
        # -------------------------------------------------------------
        if mode == "--list-motors":
            if not mount:
                print(
                    json.dumps(
                        {
                            "mount_found": False,
                            "mount_name": "None",
                            "diameter_mm": 0,
                            "motors": [],
                        }
                    )
                )
                sys.exit(0)

            # Determine mount diameter in millimeters
            mount_dia_m = 0.0
            if hasattr(mount, "getMotorMountDiameter"):
                mount_dia_m = mount.getMotorMountDiameter()
            if mount_dia_m <= 0 and hasattr(mount, "getInnerRadius"):
                mount_dia_m = mount.getInnerRadius() * 2.0

            mount_dia_mm = round(mount_dia_m * 1000.0, 1)

            db = get_motor_database()
            all_motors = extract_all_motors(db)
            matching_motors = []

            for m in all_motors:
                m_dia_mm = round(m.getDiameter() * 1000.0, 1)

                # Match motor diameter to mount size (tolerance within 1.0 mm)
                if abs(m_dia_mm - mount_dia_mm) <= 1.0 or mount_dia_mm <= 0:
                    m_mfr = str(m.getManufacturer().getDisplayName())
                    m_desig = str(m.getDesignation())
                    m_class = (
                        str(m.getImpulseClass())
                        if hasattr(m, "getImpulseClass")
                        else ""
                    )

                    matching_motors.append(
                        {
                            "full_name": f"{m_mfr} {m_desig}",
                            "manufacturer": m_mfr,
                            "designation": m_desig,
                            "diameter_mm": m_dia_mm,
                            "impulse_class": m_class,
                        }
                    )

            # Sort results by impulse class, manufacturer, designation
            matching_motors.sort(
                key=lambda x: (x["impulse_class"], x["manufacturer"], x["designation"])
            )

            result = {
                "mount_found": True,
                "mount_name": str(mount.getName()),
                "diameter_mm": mount_dia_mm,
                "total_compatible_motors": len(matching_motors),
                "motors": matching_motors,
            }
            print(json.dumps(result))
            sys.exit(0)

        # -------------------------------------------------------------
        # MODE 2: RUN SIMULATION
        # -------------------------------------------------------------
        elif mode == "--run":
            if len(sys.argv) < 10:
                print(
                    json.dumps(
                        {
                            "error": "Insufficient arguments for --run mode. Required: LAT LON WIND_MS WIND_DIR TEMP_C PRESS_HPA [MOTOR]"
                        }
                    )
                )
                sys.exit(1)

            lat, lon, ws, wd, tc, ph = map(float, sys.argv[4:10])
            motor_desig = (
                sys.argv[10]
                if len(sys.argv) > 10 and sys.argv[10].strip()
                else None
            )
            ignition_event_str = sys.argv[11] if len(sys.argv) > 11 else "AUTOMATIC"
            ejection_delay = (
                float(sys.argv[12])
                if len(sys.argv) > 12 and sys.argv[12].strip()
                else None
            )
            custom_curve = (
                json.loads(sys.argv[13])
                if len(sys.argv) > 13 and sys.argv[13].strip()
                else None
            )
            custom_metadata = (
                json.loads(sys.argv[14])
                if len(sys.argv) > 14 and sys.argv[14].strip()
                else None
            )

            sim = doc.getSimulation(0)

            selected_motor = None
            if motor_desig and mount:
                db = get_motor_database()
                all_motors = extract_all_motors(db)
                target = str(motor_desig).strip().lower()

                for m in all_motors:
                    mfr = str(m.getManufacturer().getDisplayName()).lower()
                    desig = str(m.getDesignation()).lower()
                    full = f"{mfr} {desig}"
                    if full == target or desig == target:
                        selected_motor = m
                        break

                if selected_motor is None:
                    raise RuntimeError(
                        f"Selected motor '{motor_desig}' not found in the OpenRocket motor database. "
                        "Choose a motor from the compatible motors list."
                    )

            if custom_curve is not None:
                if mount is None:
                    raise RuntimeError("The rocket file does not contain a motor mount for the custom motor.")
                selected_motor = create_custom_motor(selected_motor, custom_curve, custom_metadata)
                mount_diameter = float(mount.getMotorMountDiameter()) if hasattr(mount, "getMotorMountDiameter") else 0.0
                if mount_diameter <= 0 and hasattr(mount, "getInnerRadius"):
                    mount_diameter = float(mount.getInnerRadius()) * 2.0
                if mount_diameter > 0 and abs(selected_motor.getDiameter() - mount_diameter) > 0.001:
                    raise RuntimeError(
                        f"Custom motor diameter {selected_motor.getDiameter() * 1000:.1f} mm does not match "
                        f"the rocket mount ({mount_diameter * 1000:.1f} mm)."
                    )

            if mount and (selected_motor is not None or ejection_delay is not None):
                apply_motor_to_sim(
                    sim,
                    rocket,
                    mount,
                    selected_motor,
                    ignition_event_str if selected_motor is not None else None,
                    ejection_delay,
                )

            o = sim.getOptions()
            o.setLaunchLatitude(lat)
            o.setLaunchLongitude(lon)
            o.setISAAtmosphere(False)
            o.setLaunchTemperature(tc + 273.15)
            o.setLaunchPressure(ph * 100.0)
            o.setWindSpeedAverage(ws)
            o.setWindDirection(math.radians(wd))

            orh.run_simulation(sim)
            d = orh.get_timeseries(
                sim,
                [
                    F.TYPE_TIME,
                    F.TYPE_LATITUDE,
                    F.TYPE_LONGITUDE,
                    F.TYPE_ALTITUDE,
                    F.TYPE_ORIENTATION_THETA,
                    F.TYPE_ORIENTATION_PHI,
                    F.TYPE_ROLL_RATE,
                    F.TYPE_VELOCITY_TOTAL,
                    F.TYPE_ACCELERATION_TOTAL,
                ],
            )

            deg = lambda v: math.degrees(v) if abs(v) <= 3.2 else v
            roll_angles = []
            roll_angle = 0.0
            previous_time = None
            previous_roll_rate = None
            for time, roll_rate in zip(d[F.TYPE_TIME], d[F.TYPE_ROLL_RATE]):
                roll_rate = json_number(roll_rate)
                if previous_time is not None and previous_roll_rate is not None and roll_rate is not None:
                    elapsed = float(time) - previous_time
                    roll_angle += 0.5 * (previous_roll_rate + roll_rate) * elapsed
                roll_angles.append(roll_angle)
                if roll_rate is not None:
                    previous_time = float(time)
                    previous_roll_rate = roll_rate

            pts = [
                [
                    float(t),
                    deg(float(la)),
                    deg(float(lo)),
                    float(al),
                    json_number(theta),
                    json_number(phi),
                    roll,
                    json_number(speed),
                    json_number(acceleration),
                ]
                for t, la, lo, al, theta, phi, roll, speed, acceleration in zip(
                    d[F.TYPE_TIME],
                    d[F.TYPE_LATITUDE],
                    d[F.TYPE_LONGITUDE],
                    d[F.TYPE_ALTITUDE],
                    d[F.TYPE_ORIENTATION_THETA],
                    d[F.TYPE_ORIENTATION_PHI],
                    roll_angles,
                    d[F.TYPE_VELOCITY_TOTAL],
                    d[F.TYPE_ACCELERATION_TOTAL],
                )
            ]

            flight_data = sim.getSimulatedData()
            primary_branch = flight_data.getBranch(0)
            stats = []
            for data_type in primary_branch.getTypes():
                unit = data_type.getUnitGroup().getSIUnit().getUnit()
                stats.append(
                    {
                        "name": str(data_type.getName()),
                        "unit": str(unit),
                        "minimum": json_number(primary_branch.getMinimum(data_type)),
                        "maximum": json_number(primary_branch.getMaximum(data_type)),
                        "final": json_number(primary_branch.getLast(data_type)),
                    }
                )

            events = []
            seen_events = set()
            for branch_index in range(flight_data.getBranchCount()):
                branch = flight_data.getBranch(branch_index)
                for event in branch.getEvents():
                    event_type = str(event.getType().name())
                    event_time = json_number(event.getTime())
                    event_key = (event_type, round(event_time, 4) if event_time is not None else None)
                    if event_key in seen_events:
                        continue
                    seen_events.add(event_key)
                    source = event.getSource()
                    events.append(
                        {
                            "type": event_type,
                            "time": event_time,
                            "source": str(source.getName()) if source is not None else "",
                        }
                    )

            print(json.dumps({"points": pts, "stats": stats, "events": events}))


if __name__ == "__main__":
    main()