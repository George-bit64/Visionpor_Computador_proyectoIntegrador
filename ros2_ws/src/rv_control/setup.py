from glob import glob

from setuptools import setup

PAQUETE = "rv_control"

setup(
    name=PAQUETE,
    version="0.1.0",
    packages=[PAQUETE],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PAQUETE}"]),
        (f"share/{PAQUETE}", ["package.xml"]),
        (f"share/{PAQUETE}/config", glob("config/*.yaml")),
        (f"share/{PAQUETE}/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],      # colcon test usa pytest solo si está declarado aquí
    zip_safe=True,
    description="Decisión y control del proyecto Robot-Vision",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "nodo_control = rv_control.nodo_control:main",
            "avance_constante = rv_control.avance_constante:main",
        ],
    },
)
