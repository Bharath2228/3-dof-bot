#!/usr/bin/env python3
import os
from dotenv import load_dotenv
from flask import Flask
from ask_sdk_core.skill_builder import SkillBuilder
from flask_ask_sdk.skill_adapter import SkillAdapter
from ask_sdk_core.utils import is_request_type, is_intent_name
from ask_sdk_core.handler_input import HandlerInput  # noqa: F401 (used in type comments)
from ask_sdk_model import Response  # noqa: F401 (used in type comments)
from ask_sdk_model.ui import SimpleCard
from ask_sdk_core.dispatch_components import AbstractRequestHandler, AbstractExceptionHandler
from arduinobot_msgs.action import ArduinobotTask
from std_msgs.msg import String
import rclpy
from rclpy.node import Node
import threading
from rclpy.action import ActionClient

load_dotenv()
ALEXA_SKILL_ID = os.environ["ALEXA_SKILL_ID"]

threading.Thread(target=lambda: rclpy.init()).start()
ros_node = Node('alexa_interface')
action_client = ActionClient(ros_node, ArduinobotTask, "task_server")
voice_command_pub = ros_node.create_publisher(String, '/voice_command', 10)

app = Flask(__name__)


class LaunchRequestHandler(AbstractRequestHandler):
    def can_handle(self, handler_input):
        # type: (HandlerInput) -> bool
        return is_request_type("LaunchRequest")(handler_input)

    def handle(self, handler_input):
        # type: (HandlerInput) -> Response
        speech_text = "Hi, how can we help?"

        handler_input.response_builder.speak(speech_text).set_card(
            SimpleCard("Online", speech_text)).set_should_end_session(
            False)

        goal = ArduinobotTask.Goal()
        goal.task_number = 0
        action_client.send_goal_async(goal)

        return handler_input.response_builder.response


class PickIntentHandler(AbstractRequestHandler):
    def can_handle(self, handler_input):
        # type: (HandlerInput) -> bool
        return is_intent_name("PickIntent")(handler_input)

    def handle(self, handler_input):
        # type: (HandlerInput) -> Response
        speech_text = "Ok, I'm moving"

        handler_input.response_builder.speak(speech_text).set_card(
            SimpleCard("Pick", speech_text)).set_should_end_session(
            False)

        goal = ArduinobotTask.Goal()
        goal.task_number = 1
        action_client.send_goal_async(goal)

        return handler_input.response_builder.response


class SleepIntentHandler(AbstractRequestHandler):
    def can_handle(self, handler_input):
        # type: (HandlerInput) -> bool
        return is_intent_name("SleepIntent")(handler_input)

    def handle(self, handler_input):
        # type: (HandlerInput) -> Response
        speech_text = "Ok, see you later"

        handler_input.response_builder.speak(speech_text).set_card(
            SimpleCard("Sleep", speech_text)).set_should_end_session(
            True)

        goal = ArduinobotTask.Goal()
        goal.task_number = 2
        action_client.send_goal_async(goal)

        return handler_input.response_builder.response


class WakeIntentHandler(AbstractRequestHandler):
    def can_handle(self, handler_input):
        # type: (HandlerInput) -> bool
        return is_intent_name("WakeIntent")(handler_input)

    def handle(self, handler_input):
        # type: (HandlerInput) -> Response
        speech_text = "Hi, I am ready"

        handler_input.response_builder.speak(speech_text).set_card(
            SimpleCard("Wake", speech_text)).set_should_end_session(
            False)

        goal = ArduinobotTask.Goal()
        goal.task_number = 0
        action_client.send_goal_async(goal)

        return handler_input.response_builder.response


class PickColorIntentHandler(AbstractRequestHandler):
    def can_handle(self, handler_input):
        # type: (HandlerInput) -> bool
        return is_intent_name("PickColorIntent")(handler_input)

    def handle(self, handler_input):
        # type: (HandlerInput) -> Response
        slots = handler_input.request_envelope.request.intent.slots
        color = slots["color"].value if "color" in slots and slots["color"].value else None

        if color is None:
            speech_text = "Sorry, I didn't catch which color."
        else:
            speech_text = f"Ok, picking up the {color} one"
            msg = String()
            msg.data = f"pick up the {color} one"
            voice_command_pub.publish(msg)

        handler_input.response_builder.speak(speech_text).set_card(
            SimpleCard("Pick Color", speech_text)).set_should_end_session(
            False)

        return handler_input.response_builder.response

class SortIntentHandler(AbstractRequestHandler):
    def can_handle(self, handler_input):
        # type: (HandlerInput) -> bool
        return is_intent_name("SortIntent")(handler_input)

    def handle(self, handler_input):
        # type: (HandlerInput) -> Response
        slots = handler_input.request_envelope.request.intent.slots
        color = slots["color"].value if "color" in slots and slots["color"].value else None

        if color:
            speech_text = f"Ok, sorting the {color} blocks now"
            msg_text = f"sort out the {color} blocks"
        else:
            speech_text = "Ok, sorting the blocks now"
            msg_text = "sort the blocks"

        handler_input.response_builder.speak(speech_text).set_card(
            SimpleCard("Sort", speech_text)).set_should_end_session(
            False)

        msg = String()
        msg.data = msg_text
        voice_command_pub.publish(msg)

        return handler_input.response_builder.response


class AllExceptionHandler(AbstractExceptionHandler):

    def can_handle(self, handler_input, exception):
        # type: (HandlerInput, Exception) -> bool
        return True

    def handle(self, handler_input, exception):
        # type: (HandlerInput, Exception) -> Response

        speech = "Hmm, I don't know that. Can you please say it again?"
        handler_input.response_builder.speak(speech).ask(speech)
        return handler_input.response_builder.response


skill_builder = SkillBuilder()
skill_builder.add_request_handler(LaunchRequestHandler())
skill_builder.add_request_handler(PickIntentHandler())
skill_builder.add_request_handler(SleepIntentHandler())
skill_builder.add_request_handler(WakeIntentHandler())
skill_builder.add_request_handler(PickColorIntentHandler())
skill_builder.add_exception_handler(AllExceptionHandler())
skill_builder.add_request_handler(SortIntentHandler())

skill_adapter = SkillAdapter(
    skill=skill_builder.create(), skill_id=ALEXA_SKILL_ID, app=app)


@app.route("/")
def invoke_skill():
    return skill_adapter.dispatch_request()


skill_adapter.register(app=app, route="/")

if __name__ == "__main__":
    app.run()
