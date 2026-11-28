#!/bin/bash
# Copyright 2026 IsaacBot
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Runs RMF (isaacbot_amr_rmf.launch.xml) for the active site and restarts it when the site changes.
#
#   run_rmf.sh [launch args...]     e.g. server_uri:=ws://api-server:8000/_internal
#
# RMF_BROKER_HOST / RMF_BROKER_PORT, when set, override the broker in the site's fleet config.
#
# The site is the name in $SITES_DIR/active (written by the site manager page), else $RMF_SITE,
# else isaacbot_amr_world. An imported site lives in $SITES_DIR/<site>/ and wins over a built-in one in
# isaacbot_amr_rmf_maps. RMF is restarted when the active name changes, the active imported site is
# imported again, or the robots change. Status for the page: $SITES_DIR/rmf_status.json.
#
# Robots: $SITES_DIR/robots.json (the site manager's Robots list) replaces the robots of the site's
# fleet config; the merged config RMF runs is $SITES_DIR/.effective/fleet_<site>.yaml. Without
# robots.json the site's fleet config runs as is. When every robot in robots.json is a delivery
# robot (commanded by the delivery portal), RMF has no fleet to run: it stays stopped, with state
# "idle" in the status, until a robot is handed back to RMF. Meanwhile idle_control_api.py answers
# on the control API port (RMF_CONTROL_API_PORT, 8030), so the dashboard can say RMF is idle.
set -m

SITES_DIR="${SITES_DIR:-/sites}"
MAPS_SHARE="$(ros2 pkg prefix isaacbot_amr_rmf_maps)/share/isaacbot_amr_rmf_maps/maps"
CONFIG_SHARE="$(ros2 pkg prefix isaacbot_amr_rmf_bringup)/share/isaacbot_amr_rmf_bringup/config"
STATUS="$SITES_DIR/rmf_status.json"
ROBOTS="$SITES_DIR/robots.json"
ROBOTS_PY="${ROBOTS_PY:-/opt/site_manager/robots.py}"
mkdir -p "$SITES_DIR"

# ros2 launch refuses an empty 'name:=', so overrides are only passed when set.
OVERRIDES=()
[ -n "$RMF_BROKER_HOST" ] && OVERRIDES+=("broker_host:=$RMF_BROKER_HOST")
[ -n "$RMF_BROKER_PORT" ] && OVERRIDES+=("broker_port:=$RMF_BROKER_PORT")

LAUNCH_PID=""
IDLE_PID=""
SITE=""
ERROR=""
STARTED=0

requested_site() {
    local name=""
    [ -s "$SITES_DIR/active" ] && name="$(tr -d '[:space:]' < "$SITES_DIR/active")"
    echo "${name:-${RMF_SITE:-isaacbot_amr_world}}"
}

# Sets BUILDING, NAV_GRAPH, CONFIG for site $1; fails when neither place has it.
resolve() {
    local site="$1"
    if [ -f "$SITES_DIR/$site/$site.building.yaml" ]; then
        BUILDING="$SITES_DIR/$site/$site.building.yaml"
        NAV_GRAPH="$SITES_DIR/$site/nav_graphs/0.yaml"
        CONFIG="$SITES_DIR/$site/fleet_$site.yaml"
    else
        BUILDING="$MAPS_SHARE/$site/$site.building.yaml"
        NAV_GRAPH="$MAPS_SHARE/$site/nav_graphs/0.yaml"
        CONFIG="$CONFIG_SHARE/fleet_$site.yaml"
    fi
    [ -f "$BUILDING" ] && [ -f "$NAV_GRAPH" ] && [ -f "$CONFIG" ]
}

# What a restart depends on: the requested name, the imported version of it (if any), the robots.
# A robot's "ssh" line (where the sites page reads its maps) is not RMF's concern: robots.py
# writes one field per line, so it is left out here, and so are trailing commas (adding a field
# after another must not count as a change).
fingerprint() {
    local site
    site="$(requested_site)"
    echo "$site $(stat -c %Y "$SITES_DIR/$site/$site.building.yaml" 2>/dev/null)" \
        "$(grep -v '"ssh"' "$ROBOTS" 2>/dev/null | sed 's/,$//' | md5sum)"
}

# CONFIG with robots.json's robots, when there is a robots.json; CONFIG itself otherwise.
merge_robots() {
    [ -f "$ROBOTS" ] || return 0
    local merged="$SITES_DIR/.effective/fleet_$SITE.yaml"
    if python3 "$ROBOTS_PY" merge "$CONFIG" "$ROBOTS" "$merged" "$BUILDING"; then
        CONFIG="$merged"
    else
        ERROR="could not apply robots.json; running the site's own robots"
        echo "run_rmf: $ERROR" >&2
    fi
}

write_status() {  # state
    local tmp="$STATUS.tmp"
    printf '{"site": "%s", "state": "%s", "pid": %s, "started": %s, "error": "%s"}\n' \
        "$SITE" "$1" "${LAUNCH_PID:-0}" "$STARTED" "$ERROR" > "$tmp" && mv "$tmp" "$STATUS"
}

stop_rmf() {
    [ -n "$LAUNCH_PID" ] || return 0
    # SIGINT the whole launch group: ros2 launch orphans its nodes on SIGTERM.
    kill -INT -- "-$LAUNCH_PID" 2> /dev/null
    for _ in $(seq 30); do
        kill -0 -- "-$LAUNCH_PID" 2> /dev/null || break
        sleep 0.5
    done
    kill -KILL -- "-$LAUNCH_PID" 2> /dev/null
    wait "$LAUNCH_PID" 2> /dev/null
    LAUNCH_PID=""
}

stop_idle_api() {
    [ -n "$IDLE_PID" ] || return 0
    kill "$IDLE_PID" 2> /dev/null
    wait "$IDLE_PID" 2> /dev/null
    IDLE_PID=""
}

shutdown() {
    echo "run_rmf: stopping"
    stop_idle_api
    stop_rmf
    write_status stopped
    exit 0
}
trap shutdown INT TERM

while true; do
    WANTED="$(fingerprint)"
    SITE="$(requested_site)"
    ERROR=""
    if ! resolve "$SITE"; then
        ERROR="site $SITE not found (no building, nav graph or fleet config); running isaacbot_amr_world"
        echo "run_rmf: $ERROR" >&2
        SITE=isaacbot_amr_world
        resolve "$SITE"
    fi
    if [ -f "$ROBOTS" ] && [ "$(python3 "$ROBOTS_PY" rmf-count "$ROBOTS" 2> /dev/null)" = "0" ]; then
        echo "run_rmf: every robot is commanded by the delivery portal; RMF idle"
        STARTED="$(date +%s)"
        write_status idle
        python3 "${IDLE_API:-/usr/local/bin/idle_control_api.py}" &
        IDLE_PID=$!
        while [ "$(fingerprint)" = "$WANTED" ]; do sleep 2; done
        echo "run_rmf: site or robots changed; checking again"
        stop_idle_api
        continue
    fi
    merge_robots
    echo "run_rmf: starting RMF on site $SITE ($CONFIG)"
    ros2 launch isaacbot_amr_rmf_bringup isaacbot_amr_rmf.launch.xml site:="$SITE" \
        building_file:="$BUILDING" nav_graph_file:="$NAV_GRAPH" config_file:="$CONFIG" \
        initial_map:="$SITE" "${OVERRIDES[@]}" "$@" &
    LAUNCH_PID=$!
    STARTED="$(date +%s)"
    write_status running

    while kill -0 "$LAUNCH_PID" 2> /dev/null; do
        sleep 2
        if [ "$(fingerprint)" != "$WANTED" ]; then
            echo "run_rmf: site or robots changed (site $(requested_site)); restarting RMF"
            write_status restarting
            stop_rmf
            break
        fi
    done
    if [ -n "$LAUNCH_PID" ]; then
        wait "$LAUNCH_PID" 2> /dev/null
        ERROR="RMF exited ($?); restarting in 5 s"
        echo "run_rmf: $ERROR" >&2
        LAUNCH_PID=""
        write_status restarting
        sleep 5
    fi
done
