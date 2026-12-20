from glob import glob

from setuptools import setup

PAQUETE = "rv_perception"

setup(
    name=PAQUETE,
    version="0.1.0",
    packages=[PAQUETE],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PAQUETE}"]),
        (f"share/{PAQUETE}", ["package.xml"]),
        (f"share/{PAQUETE}/config", glob("config/*.yaml")),
        (f"share/{PAQUETE}/config/alternativas", glob("config/alternativas/*.yaml")),
        (f"share/{PAQUETE}/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],      # colcon test usa pytest solo si está declarado aquí
    zip_safe=True,
    description="Percepción visual del proyecto Robot-Vision",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "visor_camara = rv_perception.visor_camara:main",
            "nodo_percepcion = rv_perception.nodo_percepcion:main",
            "capturar_cuadro = rv_perception.capturar_cuadro:main",
            "nodo_obstaculo = rv_perception.nodo_obstaculo:main",
        ],
    },
)
