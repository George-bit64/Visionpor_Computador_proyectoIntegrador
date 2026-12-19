"""Sello de trazabilidad de las mediciones (OT-04c C-01). Módulo PURO, fuera de los paquetes.

Cada resumen de una herramienta de medición lleva una línea ``commit=… yaml_sha=… codigo_sha=…`` que identifica el HEAD,
los YAML de producción y el código de los paquetes con los que se midió. ``codigo_sha`` se añade porque el HEAD no cambia
mientras haya cambios sin confirmar en el árbol de trabajo (la IA no hace commits, regla 8).
"""
import glob
import hashlib
import os
import subprocess

RAIZ = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
YAMLS = ("ros2_ws/src/rv_control/config/control.yaml", "ros2_ws/src/rv_perception/config/percepcion.yaml")
CODIGO = ("ros2_ws/src/rv_perception/rv_perception/*.py", "ros2_ws/src/rv_control/rv_control/*.py")
LARGO_SHA = 12                   # caracteres hexadecimales que se conservan de cada sha1


def _sha1(rutas) -> str:
    """sha1 abreviado del contenido concatenado de ``rutas`` (en ese orden). Salida: cadena hexadecimal."""
    h = hashlib.sha1()
    for ruta in rutas:
        with open(ruta, "rb") as f:
            h.update(f.read())
    return h.hexdigest()[:LARGO_SHA]


def commit(raiz: str = RAIZ) -> str:
    """HEAD abreviado: variable de entorno ``COMMIT`` o ``git rev-parse``. Salida: cadena; "desconocido" si no hay git."""
    if os.environ.get("COMMIT"):
        return os.environ["COMMIT"]
    res = subprocess.run(["git", "-c", f"safe.directory={raiz}", "-C", raiz, "rev-parse", "--short", "HEAD"],
                         capture_output=True, text=True, check=False)
    return res.stdout.strip() or "desconocido"


def yaml_sha(raiz: str = RAIZ) -> str:
    """``control:<sha>,percepcion:<sha>`` de los YAML de producción. Entrada: raíz del repositorio."""
    nombres = ("control", "percepcion")
    return ",".join(f"{n}:{_sha1([os.path.join(raiz, r)])}" for n, r in zip(nombres, YAMLS))


def codigo_sha(raiz: str = RAIZ) -> str:
    """sha1 abreviado de los módulos Python de ``rv_perception`` y ``rv_control``. Entrada: raíz del repositorio."""
    return _sha1([r for patron in CODIGO for r in sorted(glob.glob(os.path.join(raiz, patron)))])


def sello(raiz: str = RAIZ) -> str:
    """Línea de trazabilidad de un resumen. Entrada: raíz del repositorio. Salida: cadena."""
    return f"commit={commit(raiz)} yaml_sha={yaml_sha(raiz)} codigo_sha={codigo_sha(raiz)}"


if __name__ == "__main__":
    import sys
    sys.stdout.write(sello() + "\n")
