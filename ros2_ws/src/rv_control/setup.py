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
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="Decisión y control del proyecto Robot-Vision",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "avance_constante = rv_control.avance_constante:main",
            "nodo_control_fsm = rv_control.nodo_control_fsm:main",
            "nodo_metricas = rv_control.nodo_metricas:main",
            "nodo_perturbacion = rv_control.nodo_perturbacion:main",
        ],
    },
)
