from setuptools import find_packages, setup

setup(
    name="catbot_description",
    version="0.1.0",
    packages=find_packages(),
    package_data={"catbot_description": ["profiles/*.json"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/catbot_description"]),
        ("share/catbot_description", ["package.xml"]),
    ],
    python_requires=">=3.10",
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="Catbot",
    maintainer_email="hiroto125takeuchi@gmail.com",
    description="Shared Catbot hardware descriptions and validation",
    license="MIT",
)
