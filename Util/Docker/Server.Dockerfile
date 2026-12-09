# syntax=docker/dockerfile:1
# Builds the Unreal Engine, packages CARLA in the Shipping configuration with native ROS 2,
# and puts the server and the Python client into a runtime image.
#
#   docker build -f Util/Docker/Server.Dockerfile --secret id=github_token,env=GH_TOKEN -t carla-server .
#   docker run --gpus all -e CARLA_MAP=Town10HD_Opt carla-server
#
# The server starts on the project's default map; a Shipping build ignores a map given on the
# command line. Set CARLA_MAP to the name of a cooked map to have it loaded at startup. The
# launcher finds the RPC port in -carla-rpc-port= only. If the map cannot be loaded, the server
# keeps running on its default map and the launcher prints the reason.
# CARLA_MAPS lists the maps to cook. Keep the project's default map (Town10HD_Opt) in it: the
# server needs it to start.
# The image is set up for the Autoware demo: it carries autoware_demo.py, its post-process
# profile and the prebuilt Town10HD_Opt Autoware map (downloaded during the build), and sets
# ROS_DOMAIN_ID=42.
#
# CARLA_SOURCE=git (default) builds CARLA_REV of tier4/carla-autoware-native and ignores the
# build context. CARLA_SOURCE=context builds the CARLA checkout sent as the build context; pass
# its commit as CARLA_REV so that a retry reuses the copy in the scratch cache. The copy is
# keyed by CARLA_REV only, so give changed sources another CARLA_REV. The engine and the content
# are keyed by their revision, not by their URL.
# UE_REPO is the GitHub repository to fetch the engine from, for example a fork that the token
# can read.
# CONTENT_REPO and CONTENT_REV select the content. For a repository over SSH, pass its key as
# the secret content_ssh_key and the server's host key line as CONTENT_SSH_KNOWN_HOSTS.
# CACHE_SOURCES=1 keeps the built engine, the content and the derived data in the scratch cache
# after a successful build. A later build reuses each one whose revision is unchanged and only
# fetches and builds what changed. The default removes them, which frees a few hundred GB.
ARG CARLA_SOURCE=git

FROM ubuntu:24.04 AS build-deps
SHELL ["/bin/bash", "-euo", "pipefail", "-c"]
RUN apt-get update \
    && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
        ca-certificates curl git git-lfs openssh-client build-essential cmake ninja-build \
        rsync unzip xz-utils libtool pkg-config file \
        python3-dev python3-venv \
        libvulkan1 libpng-dev libtiff-dev libjpeg-dev libxml2-dev \
        libnss3-dev libatk-bridge2.0-dev libxkbcommon-dev libgbm-dev \
        libpango1.0-dev libasound2-dev libsdl2-dev libfreetype-dev libxcomposite1 libxdamage1 \
        libicu74 libssl-dev libomp5 xdg-user-dirs \
    && rm -rf /var/lib/apt/lists/* \
    && useradd -m -u 10001 -s /bin/bash carla \
    && install -d -o carla -g carla /out
ENV LANG=C.UTF-8 LC_ALL=C.UTF-8 PIP_NO_CACHE_DIR=1

# The CARLA source for CARLA_SOURCE=context. Only the selected stage is built, so the default
# never transfers the build context.
FROM scratch AS carla-source-git
FROM scratch AS carla-source-context
COPY . /
FROM carla-source-${CARLA_SOURCE} AS carla-source

FROM build-deps AS build
ARG CARLA_SOURCE
ARG CARLA_REV=362d77d91cccf42e370525343f06f7dd1afba802
ARG UE_REPO=https://github.com/CarlaUnreal/UnrealEngine.git
ARG UE_REV=b76fce0e3bcbb400efe1fe38bc2d662b33e6d989
ARG CONTENT_REPO=https://bitbucket.org/carla-simulator/carla-content.git
ARG CONTENT_REV=5093d6d82704f83c0795f59e489f56b7d7b23cbf
ARG CONTENT_SSH_KNOWN_HOSTS=
ARG BUILD_JOBS=32
ARG CACHE_SOURCES=0
ARG CARLA_MAPS="/Game/Carla/Maps/Town10HD_Opt+/Game/Carla/Maps/OpenDriveMap"
USER carla
ENV CARLA_UNREAL_ENGINE_PATH=/work/engine DLSS_SDK=disabled
# Intermediate source, Git/LFS, objects, DDC and staging never enter a layer.
# The cache mount permits retrying a failed build. After success it is cleared, or with
# CACHE_SOURCES=1 keeps what the next build can reuse.
RUN --mount=type=secret,id=github_token,uid=10001 \
    --mount=type=secret,id=content_ssh_key,uid=10001 \
    --mount=type=bind,from=carla-source,target=/context \
    --mount=type=cache,id=carla-ue58-scratch,target=/work,uid=10001,gid=10001,sharing=locked <<'BUILD'
  [[ $(uname -m) == x86_64 ]]
  [[ "$BUILD_JOBS" =~ ^[1-9][0-9]*$ ]]
  export HOME=/work/home XDG_CACHE_HOME=/work/home/.cache
  export CMAKE_BUILD_PARALLEL_LEVEL="$BUILD_JOBS" GIT_TERMINAL_PROMPT=0
  # Keep MSBuild workers from holding the BuildKit scratch lock after UAT exits.
  export MSBUILDDISABLENODEREUSE=1 DOTNET_CLI_USE_MSBUILD_SERVER=0 UseSharedCompilation=false
  ubt_config="$HOME/.config/Unreal Engine/UnrealBuildTool/BuildConfiguration.xml"
  mkdir -p "$(dirname "$ubt_config")"
  cat > /tmp/ubt-config.xml <<XML
<Configuration xmlns="https://www.unrealengine.com/BuildConfiguration">
  <BuildConfiguration><MaxParallelActions>${BUILD_JOBS}</MaxParallelActions></BuildConfiguration>
</Configuration>
XML
  if ! cmp -s /tmp/ubt-config.xml "$ubt_config"; then
    cp /tmp/ubt-config.xml "$ubt_config"
  fi
  rm /tmp/ubt-config.xml

  checkout() {
    local url=$1 revision=$2 dest=$3
    if [[ -f "$dest/.docker-checkout" && $(cat "$dest/.docker-checkout") == "$revision" ]]; then
      return
    fi
    rm -rf "$dest"
    git init -q "$dest"
    git -C "$dest" remote add origin "$url"
    git -C "$dest" fetch --depth=1 --no-tags origin "$revision"
    git -C "$dest" checkout -q --detach FETCH_HEAD
    printf '%s\n' "$revision" > "$dest/.docker-checkout"
  }

  if [[ ! -f /work/engine/.docker-checkout || $(cat /work/engine/.docker-checkout) != "$UE_REV" ]]; then
    if [[ ! -s /run/secrets/github_token ]]; then
      echo 'Supply a GitHub token that can read UE_REPO with --secret id=github_token,env=GH_TOKEN' >&2
      exit 1
    fi
    # The credential is read on demand and stays out of the Git remote and layers.
    GIT_CONFIG_COUNT=1 GIT_CONFIG_KEY_0=credential.https://github.com.helper \
      GIT_CONFIG_VALUE_0='!f() { if [ "$1" = get ]; then printf "username=x-access-token\npassword="; cat /run/secrets/github_token; printf "\n"; fi; }; f' \
      checkout "$UE_REPO" "$UE_REV" /work/engine
  fi
  cd /work/engine
  if [[ ! -f .docker-setup ]]; then
    ./Setup.sh --force --no-cache
    touch .docker-setup
  fi
  if [[ ! -f .docker-editor ]]; then
    Engine/Build/BatchFiles/BuildUBT.sh
    Engine/Build/BatchFiles/Linux/Build.sh UnrealEditor Linux Development
    test -x Engine/Binaries/Linux/UnrealEditor
    touch .docker-editor
  fi

  # The content sits inside the CARLA tree but has its own revision. Move it aside, so that
  # replacing the tree for a new CARLA revision does not fetch the content again.
  content=/work/carla/Unreal/CarlaUnreal/Content/Carla
  if [[ -d "$content/.git" ]]; then
    rm -rf /work/content
    mv "$content" /work/content
  fi
  if [[ "$CARLA_SOURCE" == context ]]; then
    # Like checkout(): a new revision replaces the tree, the same one keeps its build outputs.
    if [[ ! -f /work/carla/.docker-checkout || $(cat /work/carla/.docker-checkout) != "context:$CARLA_REV" ]]; then
      test -f /context/CMakeLists.txt
      rm -rf /work/carla
      mkdir /work/carla
      cp -R --preserve=mode,links /context/. /work/carla/
      printf 'context:%s\n' "$CARLA_REV" > /work/carla/.docker-checkout
    fi
  else
    checkout https://github.com/tier4/carla-autoware-native.git "$CARLA_REV" /work/carla
  fi
  cd /work/carla
  if [[ -d /work/content ]]; then
    rm -rf "$content"
    mkdir -p "$(dirname "$content")"
    mv /work/content "$content"
  fi
  if [[ -s /run/secrets/content_ssh_key ]]; then
    # Git and Git LFS reach an SSH content repository with this key. It is copied to memory,
    # with the final newline OpenSSH requires, and never enters a layer or the scratch cache.
    install -m 600 /dev/null /dev/shm/content_key
    { cat /run/secrets/content_ssh_key; echo; } > /dev/shm/content_key
    printf '%s\n' "$CONTENT_SSH_KNOWN_HOSTS" > /dev/shm/content_known_hosts
    export GIT_SSH_COMMAND="ssh -i /dev/shm/content_key -o IdentitiesOnly=yes -o StrictHostKeyChecking=yes -o UserKnownHostsFile=/dev/shm/content_known_hosts"
  fi
  GIT_LFS_SKIP_SMUDGE=1 checkout "$CONTENT_REPO" "$CONTENT_REV" "$content"
  # This cache is locked to one build. An interrupted LFS checkout can leave
  # a lock file in the scratch repository.
  rm -f "$content/.git/index.lock"
  if [[ ! -f "$content/.docker-lfs" || $(cat "$content/.docker-lfs") != "$CARLA_MAPS" ]]; then
    lfs_scope=()
    if [[ "$CARLA_MAPS" == '/Game/Carla/Maps/Town10HD_Opt+/Game/Carla/Maps/OpenDriveMap' ]]; then
      # Neither map uses World Partition. Keep shared assets while skipping
      # the 527,000+ external actor/object files for other maps.
      git -C "$content" sparse-checkout set --no-cone '/*' '!/__ExternalActors__/' '!/__ExternalObjects__/'
      lfs_scope=(--exclude='__ExternalActors__/**,__ExternalObjects__/**')
    elif [[ $(git -C "$content" config --bool core.sparseCheckout || true) == true ]]; then
      GIT_LFS_SKIP_SMUDGE=1 git -C "$content" sparse-checkout disable
    fi
    GIT_LFS_FORCE_PROGRESS=1 git -C "$content" -c lfs.concurrenttransfers=24 lfs pull "${lfs_scope[@]}" origin
    rm -rf "$content/.git/lfs"
    printf '%s\n' "$CARLA_MAPS" > "$content/.docker-lfs"
  fi
  rm -f /dev/shm/content_key /dev/shm/content_known_hosts
  unset GIT_SSH_COMMAND

  # Use the writable venv in this RUN and retain only the packaged client wheel.
  python3 -m venv /work/venv
  export PATH="/work/venv/bin:$PATH"
  python3 -m pip install -r requirements.txt
  python3 - <<'PY'
import ast
import json
from pathlib import Path

source = Path("PythonAPI/examples/autoware_demo.py")
for node in ast.parse(source.read_text()).body:
    if isinstance(node, ast.Assign) and any(
        isinstance(target, ast.Name) and target.id == "AUTOWARE_POSTPROCESS_SETTINGS"
        for target in node.targets
    ):
        path = Path("Unreal/CarlaUnreal/Content/Carla/Config/PostProcess/autoware_demo.json")
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(ast.literal_eval(node.value)))
        break
else:
    raise SystemExit("Autoware post-process profile missing")
PY
  cmake --preset Release -DENABLE_ROS2=ON \
    -DCARLA_DLSS_SDK_PATH=disabled \
    -DPython3_EXECUTABLE=/work/venv/bin/python3 -DPython_EXECUTABLE=/work/venv/bin/python3 \
    -DCMAKE_DISABLE_FIND_PACKAGE_Qt5=ON -DCMAKE_DISABLE_FIND_PACKAGE_Qt6=ON \
    -DCARLA_UNREAL_PACKAGE_NO_COMPRESSION=ON \
    -DCARLA_UNREAL_COOK_EXTRA_ARGS=-unattended \
    -DCARLA_MAPS_TO_COOK="$CARLA_MAPS"
  package_dir="$PWD/Build/Package"
  rm -rf "$package_dir"
  cmake --build Build --target package-shipping

  shopt -s nullglob
  packages=("$package_dir"/Carla-*-Linux-Shipping)
  [[ ${#packages[@]} == 1 ]]
  package="${packages[0]}"
  test -x "$package/CarlaUnreal.sh"
  test -n "$(find "$package/CarlaUnreal" -name '*.ucas' -print -quit)"
  test -n "$(find "$package/CarlaUnreal" -name 'libcarla-ros2-native.so' -print -quit)"
  wheels=("$package"/PythonAPI/carla/dist/*cp312*.whl)
  [[ ${#wheels[@]} == 1 ]]
  mkdir -p /out/server/Tools /out/wheel /out/assets
  mv "$package"/{Engine,CarlaUnreal,CarlaUnreal.sh,VERSION,BaseRelease,LICENSE} /out/server/
  if [[ -f "$package/NOTICES.txt" ]]; then
    mv "$package/NOTICES.txt" /out/server/
  fi
  mv "$package/Tools/RecastBuilder" /out/server/Tools/
  mv "${wheels[0]}" /out/wheel/
  find /out/server -type f \( -name '*.debug' -o -name '*.sym' \) -delete
  install -m 644 PythonAPI/examples/autoware_demo.py /out/assets/
  assets=PythonAPI/examples/av_stacks/autoware
  bash "$assets/map_tools/fetch_prebuilt_maps.sh" Town10HD_Opt /out/assets/Town10HD_Opt
  cd /
  if [[ "$CACHE_SOURCES" == 1 ]]; then
    # The engine and the content are reused while UE_REV and CONTENT_REV stay the same; the
    # home directory holds the derived data and package caches.
    rm -rf /work/content
    mv "$content" /work/content
    rm -rf /work/{carla,venv}
  else
    rm -rf /work/{engine,carla,content,home,venv}
  fi
BUILD

FROM ubuntu:24.04 AS runtime
RUN apt-get update \
    && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
        libvulkan1 libsdl2-2.0-0 libomp5 libicu74 libnss3 libatk-bridge2.0-0t64 \
        libgbm1 libx11-6 libxrandr2 libxcursor1 libxi6 libxinerama1 libxkbcommon0 \
        xdg-user-dirs python3-venv libstdc++6 \
    && rm -rf /var/lib/apt/lists/* \
    && useradd -m -u 10001 -s /bin/bash carla \
    && python3 -m venv /opt/carla-client
ENV PATH="/opt/carla-client/bin:${PATH}" \
    NVIDIA_DRIVER_CAPABILITIES=graphics,utility,compute \
    ROS_DOMAIN_ID=42
RUN --mount=type=bind,from=build,source=/out/wheel,target=/wheel \
    python3 -m pip install --no-cache-dir --no-deps /wheel/*.whl \
    && python3 -c 'import carla'
COPY --from=build --chown=10001:10001 /out/server/ /opt/carla/
COPY --from=build --chown=10001:10001 /out/assets/ /opt/carla/PythonAPI/examples/
COPY --chmod=755 <<'LAUNCH' /usr/local/bin/carla-headless
#!/bin/sh
set -eu
# NVIDIA's injected ICD points to GLX, which may require a display.
nvidia_icd=/etc/vulkan/icd.d/nvidia_icd.json
if [ -z "${VK_DRIVER_FILES:-}${VK_ICD_FILENAMES:-}" ] &&
    [ -r "$nvidia_icd" ] && ldconfig -p | grep -q 'libEGL_nvidia.so.0'; then
    VK_DRIVER_FILES=$(mktemp /tmp/carla-vulkan.XXXXXX.json)
    sed 's/libGLX_nvidia.so.0/libEGL_nvidia.so.0/' "$nvidia_icd" > "$VK_DRIVER_FILES"
    export VK_DRIVER_FILES
fi
if [ -n "${CARLA_MAP:-}" ]; then
    # Ask the server for the map once it answers, on the RPC port it was started with.
    port=2000
    for argument in "$@"; do
        case "$argument" in -carla-rpc-port=*) port=${argument#*=} ;; esac
    done
    python3 - "$port" "$CARLA_MAP" <<'PY' &
import sys
import time

import carla

port, name = int(sys.argv[1]), sys.argv[2]
deadline = time.time() + 600
while True:
    try:
        client = carla.Client("127.0.0.1", port)
        client.set_timeout(5.0)
        client.get_world()
        break
    except RuntimeError as error:
        if time.time() > deadline:
            sys.exit(f"carla-headless: no answer on port {port}, {name} not loaded: {error}")
        time.sleep(2)
try:
    client.set_timeout(600.0)
    client.load_world(name)
    print(f"carla-headless: loaded {name}", flush=True)
except RuntimeError as error:
    # For example a map that is not in the package. The server keeps its default map.
    sys.exit(f"carla-headless: could not load {name}: {error}")
PY
fi
exec /opt/carla/CarlaUnreal.sh "$@"
LAUNCH
USER carla
WORKDIR /opt/carla
CMD ["carla-headless", "-RenderOffScreen", "-nosound", "-stdout", "-FullStdOutLogOutput", "-ros2", "-rmw=fastdds"]
