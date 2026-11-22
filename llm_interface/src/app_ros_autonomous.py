##!/usr/bin/env python3

from flask import Flask, render_template, request, jsonify, session
from openai import OpenAI
import os
from werkzeug.utils import secure_filename
import rospy
import actionlib.simple_action_server
from utilitiesOpenAI import *
from std_msgs.msg import String
from std_srvs.srv import Empty
from geometry_msgs.msg import PoseStamped
from llm_interface.srv import triggerGpt, triggerGptResponse, retrieveSystemState
from llm_interface.msg import goalCheckerLLMAction, goalCheckerLLMResult, goalCheckerLLMFeedback
from flask_socketio import SocketIO
import json
import time
import logging
import yaml
import subprocess
import re
import rosgraph
import math
from gazebo_plugins.srv import doorStringCommand, doorStringCommandRequest
import actionlib
import math
import heapq
from collections import deque
from utilitiesOpenAI import extractFilesFromJson, updateFilesJsonFile

script_dir = os.path.dirname(__file__)

# Log conversation feedback to the terminal
logging.basicConfig(level=logging.INFO, format="[%(levelname)s] %(message)s")

# In-memory chat history (simple session)
session = {"messages": []}

# Mode-based config
if rospy.has_param("/markerVisualizationNode/mode"):
    mode = rospy.get_param("/markerVisualizationNode/mode")
else:
    mode = "original"

if mode == "original":
    file_config = "info.json"
    file_prompt = "prompts.yaml"
    file_building_plan = "building_plan.png"
else:
    file_config = "info" + mode + ".json"
    file_prompt = "prompts" + mode + ".yaml"
    file_building_plan = "building_plan" + mode + ".png"

print(file_config)

# Definition of the chat node
class ChatNode:
    def __init__(self):
        rospy.init_node("ChatNode", anonymous=True)
        self.rosPublisher = rospy.Publisher("assistant_message", String, queue_size=10)

        self.rosServer = rospy.Service("/alert", triggerGpt, self.handleAlert)
        self.robotGoalCheckerServer = actionlib.SimpleActionServer(
            "/robot_goal_checker",
            goalCheckerLLMAction,
            self.handleRobotGoalChecker,
            auto_start=False,
        )
        self.robotGoalCheckerServer.start()

        self.retrieveSystemStateClient = rospy.ServiceProxy("/retrieve_system_state", retrieveSystemState)
        self.resetSensorsActivationClient = rospy.ServiceProxy("/resetSensorActivation", Empty)

        self.client = OpenAI()
        self.model_to_use = "gpt-4o"

        # Retry tracking for robot dispatch safety
        self.robot_retry_count = {}
        self.robot_origin_areas = {}
        self.MAX_RETRIES = 2

        # Load task instructions from yaml
        with open(f"{script_dir}/../config/{file_prompt}") as f:
            prompts_dict = yaml.load(f, Loader=yaml.SafeLoader)
        # Prefer autonomous instructions; fall back to man_in_the_loop if not present
        prompt_type = "autonomous" if "autonomous" in prompts_dict else "man_in_the_loop"
        self.task_instructions = prompts_dict[prompt_type]

        # Ensure the info.json file is available in a vector store for file_search.
        file_paths = [os.path.join(script_dir, "..", "config", file_config)]
        file_streams = [open(path, "rb") for path in file_paths]

        required_vector_store_id = None
        files_name_list, files_id_list, vector_store_id_list = extractFilesFromJson(self.client, script_dir)
        if file_config in files_name_list:
            for vector_store_id in vector_store_id_list:
                if not vector_store_id.startswith("vs_"):
                    continue
                for file in self.client.vector_stores.files.list(vector_store_id=vector_store_id):
                    retrieved_file = self.client.files.retrieve(file_id=file.id)
                    if retrieved_file.filename == file_config:
                        required_vector_store_id = vector_store_id
                        break
                if required_vector_store_id:
                    break

        if required_vector_store_id is None:
            vector_store = self.client.vector_stores.create(
                name="Environmental and ROS information for surveillance"
            )
            required_vector_store_id = vector_store.id
            self.client.vector_stores.file_batches.upload_and_poll(
                vector_store_id=required_vector_store_id, files=file_streams
            )
            for file in self.client.vector_stores.files.list(vector_store_id=required_vector_store_id):
                retrieved_file = self.client.files.retrieve(file_id=file.id)
                if retrieved_file.filename == file_config and file_config not in files_name_list:
                    files_name_list.append(file_config)
                    files_id_list.append(file.id)
                    vector_store_id_list.append(required_vector_store_id)
            updateFilesJsonFile(files_name_list, files_id_list, vector_store_id_list, script_dir)

        # Always close streams
        for fs in file_streams:
            try:
                fs.close()
            except Exception:
                pass

        if required_vector_store_id is None:
            raise RuntimeError("Unable to determine required_vector_store_id for file_search tool")

        # Define tools for Responses API
        self.tools = [
            {
                "type": "file_search",
                "vector_store_ids": [required_vector_store_id],
            },
            {
                "type": "function",
                "name": "retrieve_system_state",
                "description": "Request the current system state from the ROS data mediator.",
                "parameters": {},
            },
            {
                "type": "function",
                "name": "reset_sensors_activation",
                "description": "Deactivate all sensors in the environment.",
                "parameters": {},
            },
            {
                "type": "function",
                "name": "display_cameras",
                "description": "Open a window to visualize each camera.",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "cameras_names_list": {
                            "type": "array",
                            "description": "List of camera names.",
                            "items": {"type": "string"},
                        }
                    },
                    "required": ["cameras_names_list"],
                },
            },
            {
                "type": "function",
                "name": "control_actuator",
                "description": f"Use this function to control a sequence of door actuators in the environment via ROS service calls defined in the {file_config} file.",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "actuators_sequence": {
                            "type": "array",
                            "description": f"Ordered list of actuator commands. Each item specifies the ROS service name (from the {file_config} file) and the desired action ('open' or 'close').",
                            "items": {
                                "type": "object",
                                "properties": {
                                    "ros_service_name": {"type": "string"},
                                    "command": {"type": "string", "enum": ["open", "close"]},
                                },
                                "required": ["ros_service_name", "command"],
                            },
                        }
                    },
                    "required": ["actuators_sequence"],
                },
            },
            {
                "type": "function",
                "name": "send_robots_to_area",
                "description": "Deploy a sequence of robots to specified areas. Before moving each robot, all doors along the shortest path from the robot's current area to the target area will be automatically opened.",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "robots_sequence": {
                            "type": "array",
                            "description": "Ordered list of robots and target areas.",
                            "items": {
                                "type": "object",
                                "properties": {
                                    "robot_to_send": {"type": "string"},
                                    "area_to_reach": {"type": "string"},
                                },
                                "required": ["robot_to_send", "area_to_reach"],
                            },
                        }
                    },
                    "required": ["robots_sequence"],
                },
            },
        ]

        # Initialize conversation memory
        # Start with a system-style instruction so the model understands its role.
        session["messages"] = [
            {"role": "system", "content": self.task_instructions}
        ]

        # Enforce autonomous behavior: do not ask the operator for confirmation.
        # The LLM must call tools and execute required actions directly.
        session["messages"].append({
            "role": "system",
            "content": (
                "AUTONOMOUS_MODE: You must act without asking an operator for approval. "
                "If actions are required, call the appropriate tool (e.g. control_actuator, "
                "send_robots_to_area, retrieve_system_state). After executing tools, return a "
                "brief JSON summary of executed actions and outcomes. Do not prompt for human confirmation."
            )
        })

        # Ensure the building plan image is accessible
        required_files_names_list = [file_building_plan]
        files_name_list, files_id_list, vector_store_id_list = extractFilesFromJson(self.client, script_dir)
        for required_file_name in required_files_names_list:
            if required_file_name in files_name_list:
                required_file_id = files_id_list[files_name_list.index(required_file_name)]
                try:
                    self.img_file = self.client.files.retrieve(required_file_id)
                except Exception as e:
                    # File not found, remove from list and upload anew
                    idx = files_name_list.index(required_file_name)
                    files_name_list.pop(idx)
                    files_id_list.pop(idx)
                    vector_store_id_list.pop(idx)
                    self.img_file = self.client.files.create(
                        file=open(f"{script_dir}/static/uploads/{required_file_name}", "rb"),
                        purpose="vision",
                    )
                    files_name_list.append(required_file_name)
                    files_id_list.append(self.img_file.id)
                    vector_store_id_list.append("/")
                    updateFilesJsonFile(files_name_list, files_id_list, vector_store_id_list, script_dir)
            else:
                self.img_file = self.client.files.create(
                    file=open(f"{script_dir}/static/uploads/{required_file_name}", "rb"),
                    purpose="vision",
                )
                required_file_id = self.img_file.id
                files_name_list.append(required_file_name)
                files_id_list.append(required_file_id)
                vector_store_id_list.append("/")
                updateFilesJsonFile(files_name_list, files_id_list, vector_store_id_list, script_dir)

        print("ChatNode initialized")

    def _build_response_input(self) -> list:
        """Builds the input conversation state for the Responses API from current session."""
        input_messages = []
        for msg in session["messages"]:
            role = msg.get("role", "user")
            content_type = "input_text"
            if role == "assistant":
                content_type = "output_text"
            input_messages.append(
                {
                    "type": "message",
                    "role": role,
                    "content": [{"type": content_type, "text": msg.get("content", "")}],
                }
            )
        return input_messages

    def _extract_assistant_response(self, response):
        if hasattr(response, "output_text") and response.output_text:
            return response.output_text
        if hasattr(response, "output") and response.output:
            for item in response.output:
                if getattr(item, "type", None) == "message":
                    content_list = getattr(item, "content", [])
                    for c in content_list:
                        if getattr(c, "type", None) == "output_text":
                            return getattr(c, "text", "")
        return ""

    def _extract_tool_calls(self, response):
        """Return list of tool call dicts from a Responses API response."""
        tool_calls = []
        if not hasattr(response, "output") or not response.output:
            return tool_calls

        for item in response.output:
            if getattr(item, "type", None) == "function_call":
                tool_calls.append({
                    "name": getattr(item, "name", None),
                    "arguments": getattr(item, "arguments", None),
                    "call_id": getattr(item, "call_id", None),
                })
        return tool_calls

    def _execute_tool_call(self, call):
        """Execute a local tool implementation and append its result to history."""
        name = call.get("name")
        arguments = call.get("arguments")
        logging.info(f"[Tool] Calling: {name} with args: {arguments}")
        tool_fn = getattr(self, name, None)
        if tool_fn is None:
            output = f"Tool '{name}' not implemented."
        else:
            try:
                args = {}
                if arguments:
                    args = json.loads(arguments)
                result = tool_fn(**args) if isinstance(args, dict) else tool_fn(args)
                output = json.dumps(result) if not isinstance(result, str) else result
            except Exception as e:
                output = f"Tool '{name}' execution error: {e}"

        logging.info(f"[Tool] {name} output: {output}")

        # Add tool output back into the session so subsequent responses can use it
        session["messages"].append({
            "role": "system",
            "content": f"Tool {name} output: {output}",
        })
        return output

    def _llm_respond(self, role: str, message: str) -> str:
        """Core loop: append a message with given role, then loop for tool calls and final response."""
        session["messages"].append({"role": role, "content": message})
        logging.info(f"[Chat] {role}: {message[:200]}...")

        for _ in range(3):
            response = self.client.responses.create(
                model=self.model_to_use,
                input=self._build_response_input(),
                instructions=self.task_instructions,
                tools=self.tools,
                tool_choice="auto",
            )

            tool_calls = self._extract_tool_calls(response)
            if tool_calls:
                for call in tool_calls:
                    self._execute_tool_call(call)
                continue

            assistant_reply = self._extract_assistant_response(response)
            if assistant_reply:
                session["messages"].append({"role": "assistant", "content": assistant_reply})
                logging.info(f"[Chat] Assistant: {assistant_reply}")
                return assistant_reply

        logging.warning("[Chat] No assistant response received after tool calls")
        return ""

    def chat(self, user_message: str) -> str:
        """Handle a human user message (role='user')."""
        return self._llm_respond("user", user_message)

    def _system_chat(self, system_message: str) -> str:
        """Handle a system-triggered message (role='system'), not a human user."""
        return self._llm_respond("system", system_message)

    def handleRobotGoalChecker(self, goal):
        result = goalCheckerLLMResult()
        if not goal or not getattr(goal, "message_for_LLM", None):
            result.success = "Function handleRobotGoalChecker: No message received from robot"
            self.robotGoalCheckerServer.set_succeeded(result)
            return

        robot_message = goal.message_for_LLM
        msg_text = str(robot_message)

        # Extract robot name
        robot_name = "unknown"
        if "turtlebot3_" in msg_text:
            robot_name = msg_text.split(":")[0].strip()

        # SAFETY MEASURE: Detect if this is a FAILURE report
        is_failure = False
        if "Goal reached" not in msg_text and "Intruder" not in msg_text:
            is_failure = True

        if is_failure:
            logging.warning(f"[ChatNode] Robot {robot_name} FAILED to reach target. Message: {msg_text}")
            print(f"\n  [ChatNode] Robot {robot_name} failed to reach its target area.")
            print(f"  [ChatNode]    Message: {msg_text}")

            # Initialize retry tracking
            if robot_name not in self.robot_retry_count:
                self.robot_retry_count[robot_name] = {}
                self.robot_origin_areas[robot_name] = None

            # Determine robot's current area from Gazebo
            target_area = "unknown"
            try:
                from gazebo_msgs.srv import GetModelState, GetModelStateRequest
                gazebo_client = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)
                robot_req = GetModelStateRequest()
                robot_req.model_name = robot_name
                robot_resp = gazebo_client(robot_req)
                if robot_resp.success:
                    x_robot = robot_resp.pose.position.x
                    y_robot = robot_resp.pose.position.y
                    with open(f"{script_dir}/../config/{file_config}", "r") as f:
                        info_cfg = json.load(f)
                    areas_dict = info_cfg.get("areas", {})
                    for area_name, area_info in areas_dict.items():
                        x_range = area_info["coordinate_ranges"]["x"]
                        y_range = area_info["coordinate_ranges"]["y"]
                        if x_range["min"] <= x_robot <= x_range["max"] and y_range["min"] <= y_robot <= y_range["max"]:
                            target_area = area_name
                            break
            except Exception:
                pass

            # Increment retry count
            if target_area not in self.robot_retry_count[robot_name]:
                self.robot_retry_count[robot_name][target_area] = 0
            self.robot_retry_count[robot_name][target_area] += 1
            attempts = self.robot_retry_count[robot_name][target_area]

            print(f"  [ChatNode]    Attempt {attempts}/{self.MAX_RETRIES} for area {target_area}")

            if attempts >= self.MAX_RETRIES:
                # Max retries exceeded — send robot BACK to origin area
                origin_area = self.robot_origin_areas.get(robot_name)
                if origin_area and origin_area != target_area:
                    print(f"  [ChatNode]    Max retries reached. Sending {robot_name} back to origin area {origin_area}")
                    logging.info(f"[ChatNode]  Sending {robot_name} back to origin area {origin_area}")

                    match = re.search(r"_(\d+)$", robot_name)
                    if match:
                        number = str(int(match.group(1)))
                        service_name = "turtlebot3_" + str(number) + "/move_base/clear_costmaps"
                        try:
                            clear_costmap_client = rospy.ServiceProxy(service_name, Empty)
                            clear_costmap_client()
                        except Exception:
                            pass

                    with open(f"{script_dir}/../config/{file_config}", "r") as f:
                        info_cfg = json.load(f)
                    areas_dict = info_cfg.get("areas", {})
                    robots_dict = info_cfg["ros_publishers"]["robots"]

                    if robot_name in robots_dict and origin_area in areas_dict:
                        topic = robots_dict[robot_name]["ros_topic"]
                        ox = areas_dict[origin_area]["coordinates"]["x"]
                        oy = areas_dict[origin_area]["coordinates"]["y"]
                        temp_pub = rospy.Publisher(topic, PoseStamped, queue_size=10)
                        rospy.sleep(0.3)
                        goal_msg = PoseStamped()
                        goal_msg.pose.position.x = float(ox)
                        goal_msg.pose.position.y = float(oy)
                        goal_msg.pose.position.z = 0.0
                        goal_msg.pose.orientation.x = 0.0
                        goal_msg.pose.orientation.y = 0.0
                        goal_msg.pose.orientation.z = 0.0
                        goal_msg.pose.orientation.w = 1.0
                        goal_msg.header.stamp = rospy.Time.now()
                        goal_msg.header.frame_id = "map"
                        temp_pub.publish(goal_msg)
                        rospy.sleep(0.3)

                    self.robot_retry_count[robot_name][target_area] = 0

                    try:
                        socketio.emit("new_message", {
                            "role": "assistant",
                            "content": f"[ChatNode] Robot {robot_name} failed to reach area {target_area} after {attempts} attempts. Returning to origin area {origin_area}."
                        })
                    except Exception:
                        pass
                else:
                    print(f"  [ChatNode]    No origin area recorded for {robot_name}. Cannot send back.")
            else:
                # Retry: send robot to the same target again
                print(f"  [ChatNode]    Retrying dispatch to area {target_area} (attempt {attempts}/{self.MAX_RETRIES})")
                match = re.search(r"_(\d+)$", robot_name)
                if match:
                    number = str(int(match.group(1)))
                    service_name = "turtlebot3_" + str(number) + "/move_base/clear_costmaps"
                    try:
                        clear_costmap_client = rospy.ServiceProxy(service_name, Empty)
                        clear_costmap_client()
                    except Exception:
                        pass

                with open(f"{script_dir}/../config/{file_config}", "r") as f:
                    info_cfg = json.load(f)
                areas_dict = info_cfg.get("areas", {})
                robots_dict = info_cfg["ros_publishers"]["robots"]

                if robot_name in robots_dict and target_area in areas_dict:
                    topic = robots_dict[robot_name]["ros_topic"]
                    ax = areas_dict[target_area]["coordinates"]["x"]
                    ay = areas_dict[target_area]["coordinates"]["y"]
                    temp_pub = rospy.Publisher(topic, PoseStamped, queue_size=10)
                    rospy.sleep(0.3)
                    goal_msg = PoseStamped()
                    goal_msg.pose.position.x = float(ax)
                    goal_msg.pose.position.y = float(ay)
                    goal_msg.pose.position.z = 0.0
                    goal_msg.pose.orientation.x = 0.0
                    goal_msg.pose.orientation.y = 0.0
                    goal_msg.pose.orientation.z = 0.0
                    goal_msg.pose.orientation.w = 1.0
                    goal_msg.header.stamp = rospy.Time.now()
                    goal_msg.header.frame_id = "map"
                    temp_pub.publish(goal_msg)
                    rospy.sleep(0.3)

            result.success = f"Robot {robot_name} failed to reach target — retry {attempts}/{self.MAX_RETRIES}"
            self.robotGoalCheckerServer.set_succeeded(result)
            return

        # ── SUCCESS: Robot reached its target area ──
        # Reset retry count
        if robot_name in self.robot_retry_count:
            self.robot_retry_count[robot_name] = {}

        # Forward the robot's message to the LLM as before
        assistant_reply = self._system_chat(robot_message)

        # Emit an explicit assistant message with the intruder detection report
        # so the operator sees a clear LLM-authored message, not a user-written one.
        try:
            socketio.emit("new_message", {
                "role": "assistant",
                "content": f"{assistant_reply}"
            })
        except Exception:
            pass

        result.success = f"Robot {robot_name} reached target — processing report via LLM"
        self.robotGoalCheckerServer.set_succeeded(result)

    def handleAlert(self, req):
        if not req or not getattr(req, "alert_info", None):
            return triggerGptResponse("Failed")

        try:
            request_info = json.loads(req.alert_info)
        except Exception:
            return triggerGptResponse("Failed")

        with open(f"{script_dir}/../config/{file_config}", "r") as f:
            info = json.load(f)

        areas_dict = info.get("areas", {})
        request_info.pop("robots_list_names", None)
        request_info.pop("sensors_list_names", None)
        request_info.pop("actuators_list_names", None)

        # Include area definitions and connections from the config so the LLM
        # can reason about positions and paths without relying on file_search.
        request_info["area_definitions"] = areas_dict
        request_info["area_connections"] = info.get("areas_connections", [])

        # Calculate distance analysis between robots and areas.
        # NOTE: The underlying selection uses graph_path_cost (traversed connections).
        # distance_analysis is preserved for LLM context and UI display. Each entry
        # now reports both Euclidean distance and graph-based path cost.
        distance_analysis = {}
        robots_positions = {}
        area_connections = info.get("areas_connections", [])
        graph = self._build_area_graph(area_connections)
        graph_weights = self._build_area_weights(area_connections)

        for robot_name, robot_info in request_info.get("robots", {}).items():
            x, y, _ = robot_info.get("current_position", (0, 0, 0))
            robots_positions[robot_name] = (x, y)
            distance_analysis[robot_name] = {}
            
            # Find current area and calculate distances to other areas
            current_area = None
            for area_name, area_info in areas_dict.items():
                x_range = area_info["coordinate_ranges"]["x"]
                y_range = area_info["coordinate_ranges"]["y"]
                if x_range["min"] <= x <= x_range["max"] and y_range["min"] <= y <= y_range["max"]:
                    request_info["robots"][robot_name]["current_area"] = area_name
                    current_area = area_name
                    break
            
            for area_name, area_info in areas_dict.items():
                area_x = area_info["coordinates"]["x"]
                area_y = area_info["coordinates"]["y"]
                euclidean = math.sqrt((x - area_x) ** 2 + (y - area_y) ** 2)
                
                # Compute graph path cost: number of area connections in shortest path
                path_cost = self._graph_path_cost(current_area, area_name, graph, graph_weights)
                if path_cost is None:
                    path_cost = 1e6
                else:
                    path_cost = float(path_cost)
                
                # Store distance_analysis as nested dict for LLM context
                distance_analysis[robot_name][area_name] = {
                    "euclidean": round(euclidean, 2),
                    "path_connections": round(path_cost, 2) if path_cost != 1e6 else None,
                    "connections": round(path_cost, 2)
                }
            
            request_info["robots"][robot_name].pop("current_orientation", None)

        # Calculate robot-to-robot distances
        robot_pairs_distances = {}
        robot_names_list = list(robots_positions.keys())
        for i, robot1 in enumerate(robot_names_list):
            for robot2 in robot_names_list[i+1:]:
                x1, y1 = robots_positions[robot1]
                x2, y2 = robots_positions[robot2]
                dist = math.sqrt((x1 - x2) ** 2 + (y1 - y2) ** 2)
                robot_pairs_distances[f"{robot1}_to_{robot2}"] = round(dist, 2)

        # Add distance analysis to request
        request_info["distance_analysis"] = {
            "robot_to_areas": distance_analysis,
            "robot_to_robot": robot_pairs_distances
        }

        # Keep sensor positions so the LLM can reason about their locations
        # Only remove orientation data which is not needed for decision-making
        for sensor_info in request_info.get("sensors", {}).values():
            sensor_info.pop("orientation", None)
        for door_info in request_info.get("actuators", {}).values():
            # Keep position so the LLM knows where doors are located
            door_info.pop("state", None)

        # Log distance information
        logging.info(f"Distance Analysis: Robot-to-Areas: {distance_analysis}")
        logging.info(f"Robot-to-Robot Distances: {robot_pairs_distances}")

        # Automatically dispatch the nearest robot to the area(s) of activated sensors.
        try:
            activated_sensors = request_info.get("activated_sensors", [])
            affected_areas = set()
            for area_name, area_info in areas_dict.items():
                sensors = area_info.get("sensors", [])
                for s in activated_sensors:
                    # Regular sensor match (Lidar/Camera)
                    if s in sensors:
                        affected_areas.add(area_name)
                    # If a robot detected the actor, map the robot to its area using its position
                    elif isinstance(s, str) and s.startswith("turtlebot") and s in request_info.get("robots", {}):
                        robot_pos = request_info["robots"].get(s, {}).get("current_position", None)
                        if robot_pos:
                            x_r, y_r, _ = robot_pos
                            x_range = area_info["coordinate_ranges"]["x"]
                            y_range = area_info["coordinate_ranges"]["y"]
                            if x_range["min"] <= x_r <= x_range["max"] and y_range["min"] <= y_r <= y_range["max"]:
                                affected_areas.add(area_name)

            robots_sequence = []
            for area in affected_areas:
                # Find nearest robot to this area using the precomputed distance_analysis.
                # Selection priority:
                #   1. Smallest graph path connections (traversed area connections)
                #   2. If connections tie, smallest Euclidean distance (as tie-breaker)
                nearest_robot = None
                nearest_connections = float("inf")
                nearest_euclidean = float("inf")

                for robot_name, areas_map in distance_analysis.items():
                    area_data = areas_map.get(area, None)
                    if area_data is None:
                        continue

                    conn = area_data.get("connections", 1e6)
                    euc = area_data.get("euclidean", 1e6)

                    # Primary: fewest connections
                    if conn < nearest_connections:
                        nearest_connections = conn
                        nearest_euclidean = euc
                        nearest_robot = robot_name
                    elif conn == nearest_connections and conn != 1e6:
                        # Tie on connections: use Euclidean distance as tie-breaker
                        if euc < nearest_euclidean:
                            nearest_euclidean = euc
                            nearest_robot = robot_name

                if nearest_robot:
                    robots_sequence.append({"robot_to_send": nearest_robot, "area_to_reach": area})

            if robots_sequence:
                # Build detailed per-robot dispatch info showing how many areas each robot crosses
                dispatch_lines = []
                for item in robots_sequence:
                    robot = item.get("robot_to_send")
                    area = item.get("area_to_reach")
                    area_data = distance_analysis.get(robot, {}).get(area, {})
                    connections = area_data.get("connections", 1e6)
                    euclidean = area_data.get("euclidean", 1e6)
                    if connections == 1e6:
                        conn_text = "unknown (unreachable)"
                    elif connections == 0:
                        conn_text = "0 (already in target area)"
                    elif connections == 1:
                        conn_text = f"1 area connection ({euclidean:.2f} m straight-line)"
                    else:
                        conn_text = f"{connections} area connections ({euclidean:.2f} m straight-line)"
                    dispatch_lines.append(f"• {robot} → Area {area}: {conn_text}")

                dispatch_summary = "\n".join(dispatch_lines)

                try:
                    dispatch_result = self.send_robots_to_area(robots_sequence)
                    logging.info(f"Dispatch result for alert: {dispatch_result}")
                    # Inform UI about automatic dispatch with area-crossing details
                    try:
                        socketio.emit("new_message", {
                            "role": "assistant",
                            "content": f"Automatic robot dispatch:\n{dispatch_summary}\n\n{json.dumps(dispatch_result)}"
                        })
                    except Exception:
                        pass
                except Exception as e:
                    logging.warning(f"Failed to dispatch robots automatically: {e}")
        except Exception as e:
            logging.warning(f"Error while attempting automatic robot dispatch: {e}")

        # Alert-triggered message — use system role, not user (the alert came from the system, not a human)
        assistant_reply = self._system_chat(json.dumps(request_info))
        socketio.emit("new_message", {"role": "assistant", "content": assistant_reply})
        return triggerGptResponse("Success")

    def reset_sensors_activation(self):
        self.resetSensorsActivationClient()
        return "All sensors deactivated"

    def retrieve_system_state(self):
        response = self.retrieveSystemStateClient()
        system_state = json.loads(response.system_state)
        with open(f"{script_dir}/../config/{file_config}", "r") as f:
            info = json.load(f)
        areas_dict = info.get("areas", {})

        system_state.pop("robots_list_names", None)
        system_state.pop("sensors_list_names", None)
        system_state.pop("actuators_list_names", None)

        # Include area definitions and connections from the config so the LLM
        # can reason about positions and paths without relying on file_search.
        system_state["area_definitions"] = areas_dict
        system_state["area_connections"] = info.get("areas_connections", [])

        for robot_name, robot_data in system_state.get("robots", {}).items():
            x, y, z = robot_data.get("current_position", (0, 0, 0))
            for area_name, area_info in areas_dict.items():
                x_range = area_info["coordinate_ranges"]["x"]
                y_range = area_info["coordinate_ranges"]["y"]
                if x_range["min"] <= x <= x_range["max"] and y_range["min"] <= y <= y_range["max"]:
                    system_state["robots"][robot_name]["current_area"] = area_name
                    break
            system_state["robots"][robot_name].pop("current_orientation", None)

        # Keep sensor positions so the LLM can reason about their locations
        for sensor_info in system_state.get("sensors", {}).values():
            sensor_info.pop("orientation", None)
        for door_name, door_info in system_state.get("actuators", {}).items():
            # Keep position so the LLM knows where doors are located
            door_info.pop("state", None)

        return json.dumps(system_state)

    def _build_area_graph(self, areas_connections):
        """
        Build adjacency list: area -> [(neighbor_area, door_name)]
        """
        graph = {}
        for conn in areas_connections:
            areas = conn.get("connected_areas", [])
            door = conn.get("connection", None)
            if len(areas) != 2 or door is None:
                continue
            if "outdoor" in areas:
                continue
            a1, a2 = areas[0], areas[1]
            graph.setdefault(a1, []).append((a2, door))
            graph.setdefault(a2, []).append((a1, door))
        return graph

    def _build_area_weights(self, areas_connections):
        """
        Assign cost 1.0 to each area connection.
        Doors, open passages, and other connections are all equal.
        Only walls/detour connections carry a higher weight if explicitly marked.
        """
        weights = {}
        for conn in areas_connections:
            door = conn.get("connection", None)
            if not door:
                continue
            # Every connection costs 1.0 regardless of type
            weights[door] = 1.0
        return weights

    def _graph_path_cost(self, start_area, target_area, graph, weights=None):
        """
        Compute the minimum number of area connections from start_area to target_area.

        Each traversed area connection costs exactly 1.0.
        Returns None if no path exists.
        """
        if start_area == target_area:
            return 0

        if weights is None:
            weights = {}

        # Priority queue: (connections_count, current_area)
        pq = [(0, start_area)]
        visited = set()

        while pq:
            conns, current = heapq.heappop(pq)
            if current in visited:
                continue
            visited.add(current)

            if current == target_area:
                return conns

            for neighbor, edge in graph.get(current, []):
                if neighbor in visited:
                    continue
                edge_cost = weights.get(edge, 1.0)
                heapq.heappush(pq, (conns + edge_cost, neighbor))

        return None

    def _euclidean_distance(self, point_a, point_b):
        """
        Standard Euclidean distance between two (x, y) points.
        Used only as tie-breaker when path lengths tie.
        """
        ax, ay = point_a
        bx, by = point_b
        return math.sqrt((ax - bx) ** 2 + (ay - by) ** 2)

    def _find_path_and_open_doors(self, robot_current_area, target_area):
        """
        BFS-based pathfinding using areas_connections from the config.
        Opens all doors along the shortest path from robot_current_area to target_area.
        Returns a string summary of opened doors (or empty if none needed).
        """
        with open(f"{script_dir}/../config/{file_config}", "r") as f:
            info = json.load(f)

        areas_connections = info.get("areas_connections", [])

        # Build adjacency list: area -> [(neighbor_area, door_name)]
        # Include ALL connections (including open_passage/open) for BFS pathfinding.
        # Skip connections to "outdoor" since that's not a navigable area.
        graph = {}
        for conn in areas_connections:
            areas = conn.get("connected_areas", [])
            door = conn.get("connection", None)
            if len(areas) != 2 or door is None:
                continue
            if "outdoor" in areas:
                continue
            a1, a2 = areas[0], areas[1]
            graph.setdefault(a1, []).append((a2, door))
            graph.setdefault(a2, []).append((a1, door))

        # BFS to find shortest path (list of areas)
        if robot_current_area not in graph or target_area not in graph:
            logging.info(f"[Path] No graph data for {robot_current_area} or {target_area}, skipping door opening")
            return "No doors needed (areas not connected by graph)"

        visited = {robot_current_area}
        queue = deque([(robot_current_area, [robot_current_area])])

        path_areas = None
        while queue:
            current, path = queue.popleft()
            if current == target_area:
                path_areas = path
                break
            for neighbor, _ in graph.get(current, []):
                if neighbor not in visited:
                    visited.add(neighbor)
                    queue.append((neighbor, path + [neighbor]))

        if path_areas is None or len(path_areas) < 2:
            logging.info(f"[Path] No path found from {robot_current_area} to {target_area}")
            return "No path found between areas"

        # Collect doors along the path (door between consecutive areas)
        # Skip open_passage / open connections since they don't have physical doors.
        doors_to_open = []
        for i in range(len(path_areas) - 1):
            a_from = path_areas[i]
            a_to = path_areas[i + 1]
            for neighbor, door in graph.get(a_from, []):
                if neighbor == a_to and door not in ("open_passage", "open"):
                    doors_to_open.append(door)
                    break

        if not doors_to_open:
            logging.info(f"[Path] No doors to open on path from {robot_current_area} to {target_area}")
            return "All passages are open (no doors to open)"

        logging.info(f"[Path] Opening doors {doors_to_open} along path: {' -> '.join(path_areas)}")

        # Open all doors along the path using control_actuator-like logic
        opened_doors = []
        master = rosgraph.Master('/rospy')
        services_info = master.getSystemState()[2]
        ros_service_names_list = [s[0] for s in services_info]

        # Map door names to their ROS service names
        actuators = info.get("ros_services", {}).get("actuators", {})
        for door_name in doors_to_open:
            if door_name not in actuators:
                opened_doors.append({"door": door_name, "success": False, "info": "Door not found in config"})
                continue

            ros_service_name = actuators[door_name]["ros_service_name"]

            if ros_service_name not in ros_service_names_list:
                opened_doors.append({"door": door_name, "success": False, "info": f"Service {ros_service_name} not available"})
                continue

            try:
                rospy.wait_for_service(ros_service_name, timeout=5)
                service_client = rospy.ServiceProxy(ros_service_name, doorStringCommand)
                req = doorStringCommandRequest()
                req.command = "open"
                service_client(req)
                opened_doors.append({"door": door_name, "success": True, "info": ""})
                logging.info(f"[Path] Opened door {door_name} via {ros_service_name}")
            except Exception as e:
                opened_doors.append({"door": door_name, "success": False, "info": str(e)})

        return json.dumps(opened_doors)

    def send_robots_to_area(self, robots_sequence):
        with open(f"{script_dir}/../config/{file_config}", "r") as f:
            info = json.load(f)

        robots_dict = info["ros_publishers"]["robots"]
        robots_list = robots_dict.keys()

        areas_dict = info["areas"]
        areas_list = areas_dict.keys()

        # Build robot current_area mapping
        # We retrieve system state to know each robot's current area
        # If system state is unavailable, fall back to showing a warning
        robot_current_areas = {}
        try:
            system_state_str = self.retrieve_system_state()
            system_state = json.loads(system_state_str)
            for robot_name, robot_data in system_state.get("robots", {}).items():
                robot_current_areas[robot_name] = robot_data.get("current_area", None)
        except Exception as e:
            logging.warning(f"Could not retrieve system state for current areas: {e}")

        robot_deployment_correctness = {}

        for robot_to_deploy in robots_sequence:
            robot = robot_to_deploy.get("robot_to_send")
            area = robot_to_deploy.get("area_to_reach")

            if robot in robots_list:
                if area in areas_list:
                    # Before moving the robot, open doors along the path
                    current_area = robot_current_areas.get(robot, None)
                    if current_area and current_area != area:
                        door_result = self._find_path_and_open_doors(current_area, area)
                        logging.info(f"[Dispatch] Doors opened for {robot} from {current_area} to {area}: {door_result}")
                        robot_deployment_correctness[f"{robot}_door_opening"] = door_result
                    elif current_area == area:
                        logging.info(f"[Dispatch] Robot {robot} is already in area {area}, no doors needed")
                    else:
                        logging.info(f"[Dispatch] Unknown current area for {robot}, skipping door opening")

                    topic = robots_dict[robot]["ros_topic"]
                    area_x = areas_dict[area]["coordinates"]["x"]
                    area_y = areas_dict[area]["coordinates"]["y"]

                    # Create a temporary client to call the clear_costmap service for all robots:
                    match = re.search(r"_(\d+)$", robot)
                    number = str(int(match.group(1)))
                    service_name = "turtlebot3_" + str(number) + "/move_base/clear_costmaps"
                    clear_costmap_client = rospy.ServiceProxy(service_name, Empty)

                    clear_costmap_client()

                    # Create a temporary publisher with the given topic
                    temp_pub = rospy.Publisher(topic, PoseStamped, queue_size=10)

                    # Wait to register the publisher
                    rospy.sleep(0.5)

                    goal_msg = PoseStamped()

                    goal_msg.pose.position.x = float(area_x)
                    goal_msg.pose.position.y = float(area_y)
                    goal_msg.pose.position.z = 0.0
                    goal_msg.pose.orientation.x = 0.0
                    goal_msg.pose.orientation.y = 0.0
                    goal_msg.pose.orientation.z = 0.0
                    goal_msg.pose.orientation.w = 1.0
                    goal_msg.header.stamp = rospy.Time.now()
                    goal_msg.header.frame_id = "map"

                    # Publish the goal message
                    temp_pub.publish(goal_msg)

                    # Wait to transmit the message
                    rospy.sleep(0.5)

                    robot_deployment_correctness[robot] = {
                        "deployment_success": True,
                        "additional_info": None
                    }
                else:
                    robot_deployment_correctness[robot] = {
                        "deployment_success": False,
                        "additional_info": "Wrong area letter considered"
                    }
            else:
                robot_deployment_correctness[robot] = {
                    "deployment_success": False,
                    "additional_info": "Wrong robot name considered"
                }

        return f"Summary of robots deployments correctness: {json.dumps(robot_deployment_correctness)}"

    def display_cameras(self, cameras_names_list):
        with open(f"{script_dir}/../config/{file_config}", "r") as f:
            info = json.load(f)

        sensors_dict = info["ros_subscribers"]["sensors"]
        cameras_list = sensors_dict.keys()

        camera_names_correctness = {}
        topics_list = []

        for camera_name in cameras_names_list:
            camera_name_lower = camera_name.lower()

            if camera_name_lower in cameras_list:
                topics_list.append(sensors_dict[camera_name_lower]["ros_topic"])
                camera_names_correctness[camera_name_lower] = {
                    "correctness": True,
                    "reason": ""
                }
            else:
                camera_names_correctness[camera_name_lower] = {
                    "correctness": False,
                    "reason": "wrong name"
                }

        subprocess.Popen(["python3", f"{script_dir}/display_camera.py"] + topics_list)

        return f"Summary of cameras names correctness: {json.dumps(camera_names_correctness)}"

    def control_actuator(self, actuators_sequence):
        master = rosgraph.Master('/rospy')
        services_info = master.getSystemState()[2]  # [publishers, subscribers, services]

        # Estrai solo i nomi dei servizi
        ros_service_names_list = [service_info[0] for service_info in services_info]

        responses_list = []

        for actuator in actuators_sequence:
            ros_service_name = actuator.get("ros_service_name")
            command = actuator.get("command")

            if ros_service_name in ros_service_names_list:
                try:
                    rospy.wait_for_service(ros_service_name, timeout=5)
                except rospy.ROSException as e:
                    response = {
                        "ros_service_name": ros_service_name,
                        "success": "false",
                        "additional_info": str(e)
                    }
                    responses_list.append(response)
                    continue

                try:
                    service_client = rospy.ServiceProxy(ros_service_name, doorStringCommand)

                    req = doorStringCommandRequest()
                    req.command = command

                    resp = service_client(req)

                    response = {
                        "ros_service_name": ros_service_name,
                        "success": "true",
                        "additional_info": ""
                    }
                    responses_list.append(response)

                except rospy.ServiceException as e:
                    response = {
                        "ros_service_name": ros_service_name,
                        "success": "false",
                        "additional_info": str(e)
                    }
                    responses_list.append(response)
            else:
                response = {
                    "ros_service_name": ros_service_name,
                    "success": "false",
                    "additional_info": f"Wrong ros service name considered. Check again in the {file_config} file"
                }
                responses_list.append(response)

        return str(responses_list)


chatNode = ChatNode()

app = Flask(__name__)
app.secret_key = "supersegreta"

socketio = SocketIO(app)

DEFAULT_MESSAGE = chatNode.task_instructions
DEFAULT_IMAGE = f"static/uploads/{file_building_plan}"


@app.route("/")
def index():
    return render_template("index.html", default_message=DEFAULT_MESSAGE, default_image=DEFAULT_IMAGE)


@app.route("/chat", methods=["POST"])
def chat():
    data = request.json or {}
    user_message = (data.get("message") or "").strip()
    if not user_message:
        return jsonify({"error": "Messaggio vuoto"}), 400

    print(f"User message: {user_message}")

    try:
        assistant_reply = chatNode.chat(user_message)
        if not assistant_reply:
            return jsonify({"error": "Nessuna risposta dall'LLM (controlla i log)."}), 500
        print(f"LLM response: {assistant_reply}")
        return jsonify({"reply": assistant_reply})
    except Exception as e:
        return jsonify({"error": str(e)}), 500


@app.route("/upload", methods=["POST"])
def upload_image():
    if "image" not in request.files:
        return jsonify({"error": "Nessun file caricato"}), 400
    file = request.files["image"]
    if file.filename == "":
        return jsonify({"error": "Nome file non valido"}), 400
    filename = secure_filename(file.filename)
    file_path = os.path.join(script_dir, "static", "uploads", filename)
    file.save(file_path)
    return jsonify({"image_url": f"{script_dir}/static/uploads/{filename}"})


@app.route("/reset", methods=["POST"])
def reset_chat():
    session.pop("messages", None)
    return jsonify({"message": "Chat resettata!"})


if __name__ == "__main__":
    app.run(debug=False)
