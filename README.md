# Mi Proyecto Mesh Lite

Basado en el ejemplo [mesh_local_control](https://github.com/espressif/esp-mesh-lite/tree/release/v1.0/examples/mesh_local_control) de ESP-Mesh-Lite.

## Requisitos

- ESP-IDF v5.x
- Python 3.x

## Instalación

```bash
# 1. Clonar con submodules
git clone --recursive https://github.com/TU_USUARIO/mi_proyecto_mesh.git
cd mi_proyecto_mesh

# 2. Cambiar a la rama de trabajo
git checkout fix/esp-mesh-lite-compat

# 3. Actualizar submódulos
git submodule update --init --recursive
cd esp-mesh-lite

# 4. Cambiar la rama del submódulo
git checkout fix/esp-mesh-lite-compat
cd ..

# 5. Crear symlinks de componentes
./setup_components.sh

# 6. Configurar y compilar
idf.py set-target esp32
idf.py menuconfig
idf.py build
idf.py flash monitor