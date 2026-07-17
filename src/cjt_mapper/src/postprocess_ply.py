#!/usr/bin/env python3
import argparse
import os
import sys
import numpy as np
from plyfile import PlyData, PlyElement


def get_rotation_matrix(roll_deg, pitch_deg, yaw_deg):
    """Berechnet die 3D-Rotationsmatrix aus Roll (X), Pitch (Y) und Yaw (Z) in Grad."""
    r = np.radians(roll_deg)
    p = np.radians(pitch_deg)
    y = np.radians(yaw_deg)

    # Rotation um X-Achse
    Rx = np.array(
        [[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]]
    )

    # Rotation um Y-Achse
    Ry = np.array(
        [[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]]
    )

    # Rotation um Z-Achse
    Rz = np.array(
        [[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]]
    )

    # Gesamt-Rotationsmatrix (Reihenfolge: Z * Y * X)
    return np.dot(Rz, np.dot(Ry, Rx))


def postprocess(args):
    if not os.path.exists(args.input):
        print(f"[-] Fehler: Datei {args.input} existiert nicht.")
        sys.exit(1)

    print(f"[*] Lade PLY-Datei: {args.input}")
    plydata = PlyData.read(args.input)

    if "vertex" not in plydata:
        print("[-] Fehler: Keine 'vertex'-Daten in der PLY-Datei gefunden.")
        sys.exit(1)

    vertex_data = plydata["vertex"].data

    # Extrahiere XYZ Koordinaten
    xyz = np.vstack([vertex_data["x"], vertex_data["y"], vertex_data["z"]]).T

    # --- 1. ROTATION ---
    if args.roll != 0.0 or args.pitch != 0.0 or args.yaw != 0.0:
        print(
            f"[*] Rotiere um Ursprung (0,0,0) -> Roll(X): {args.roll}°, Pitch(Y): {args.pitch}°, Yaw(Z): {args.yaw}°"
        )
        R = get_rotation_matrix(args.roll, args.pitch, args.yaw)
        xyz_transformed = np.dot(xyz, R.T)
    else:
        print("[*] Keine Rotation angegeben. Überspringe...")
        xyz_transformed = xyz.copy()

    # --- 2. ACHSEN-FILTERUNG (Bounding Box) ---
    print("[*] Wende Achsenfilter an...")

    # Masken für jede Achse erstellen (Standard: True für alle Punkte)
    mask = np.ones(len(xyz_transformed), dtype=bool)

    # X-Achse filtern
    if args.xmin is not None:
        mask &= xyz_transformed[:, 0] >= args.xmin
    if args.xmax is not None:
        mask &= xyz_transformed[:, 0] <= args.xmax

    # Y-Achse filtern
    if args.ymin is not None:
        mask &= xyz_transformed[:, 1] >= args.ymin
    if args.ymax is not None:
        mask &= xyz_transformed[:, 1] <= args.ymax

    # Z-Achse filtern
    if args.zmin is not None:
        mask &= xyz_transformed[:, 2] >= args.zmin
    if args.zmax is not None:
        mask &= xyz_transformed[:, 2] <= args.zmax

    num_kept = np.sum(mask)
    num_removed = len(mask) - num_kept
    print(f"    Behalten: {num_kept} Punkte, Entfernt: {num_removed} Punkte.")

    if num_kept == 0:
        print("[-] Fehler: Keine Punkte verbleiben nach der Filterung!")
        sys.exit(1)

    # --- 3. NEUE PLY-DATEN ERSTELLEN ---
    # Behält alle originalen Felder (wie Intensity) exakt bei
    filtered_vertex_data = vertex_data[mask]

    # Transformierte Koordinaten zurückschreiben
    filtered_vertex_data["x"] = xyz_transformed[mask, 0]
    filtered_vertex_data["y"] = xyz_transformed[mask, 1]
    filtered_vertex_data["z"] = xyz_transformed[mask, 2]

    new_vertex_element = PlyElement.describe(
        filtered_vertex_data, "vertex", comments=plydata["vertex"].comments
    )

    # Falls andere Elemente existieren (z.B. Material-Infos oder Kommentare), mitspeichern
    new_elements = [
        new_vertex_element if el.name == "vertex" else el for el in plydata.elements
    ]
    new_ply = PlyData(new_elements, text=plydata.text)

    # --- 4. SPEICHERN ---
    print(f"[+] Speichere Ergebnis unter: {args.output}")
    new_ply.write(args.output)
    print("[+] Fertig!")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="Erweitertes Postprocessing von PLY-Dateien (3D-Rotation & 6-Wege-Clipping)"
    )
    # Ein-/Ausgabe
    parser.add_argument(
        "--input", "-i", required=True, help="Pfad zur originalen .ply Datei"
    )
    parser.add_argument(
        "--output", "-o", default="output_processed.ply", help="Ausgabepfad"
    )

    # Rotationen (separat)
    parser.add_argument(
        "--roll",
        "-r",
        type=float,
        default=0.0,
        help="Rotation um die X-Achse in Grad",
    )
    parser.add_argument(
        "--pitch",
        "-p",
        type=float,
        default=0.0,
        help="Rotation um die Y-Achse in Grad",
    )
    parser.add_argument(
        "--yaw",
        "-y",
        type=float,
        default=0.0,
        help="Rotation um die Z-Achse in Grad",
    )

    # Filter für die 3 Achsen (optional)
    parser.add_argument(
        "--xmin", type=float, default=None, help="Minimaler X-Wert"
    )
    parser.add_argument(
        "--xmax", type=float, default=None, help="Maximaler X-Wert"
    )
    parser.add_argument(
        "--ymin", type=float, default=None, help="Minimaler Y-Wert"
    )
    parser.add_argument(
        "--ymax", type=float, default=None, help="Maximaler Y-Wert"
    )
    parser.add_argument(
        "--zmin", type=float, default=None, help="Minimaler Z-Wert"
    )
    parser.add_argument(
        "--zmax", type=float, default=None, help="Maximaler Z-Wert"
    )

    args = parser.parse_args()
    postprocess(args)