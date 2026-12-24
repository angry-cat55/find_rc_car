"""Nav2 노드의 로드 응답이 끊기면 컨테이너에 등록됐는지 직접 확인한다."""

from threading import Event  # launch의 ROS 실행기가 서비스 응답을 처리할 때까지 기다린다.
import time

from composition_interfaces.srv import ListNodes, LoadNode
from launch import Action
from launch.events import Shutdown
from launch.logging import get_logger
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions.load_composable_nodes import get_composable_node_load_request
from launch_ros.ros_adapters import get_ros_node


def call_service(client, request, context, timeout):
    """서비스 응답이 없으면 제한 시간 뒤 제어를 돌려준다."""
    deadline = time.monotonic() + timeout
    while not context.is_shutdown:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return None
        if client.wait_for_service(timeout_sec=min(remaining, 0.25)):
            break
    else:
        return None

    finished = Event()
    future = client.call_async(request)
    future.add_done_callback(lambda _: finished.set())
    while not context.is_shutdown:
        if future.done():
            return future.result()
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            break
        finished.wait(min(remaining, 0.25))
    client.remove_pending_request(future)
    future.cancel()
    return None


class ConfirmComponents(Action):
    """모든 노드를 한 번씩 요청하고, 생성 확인이 끝난 뒤 다음 단계를 시작한다."""

    def __init__(self, container, components):
        super().__init__()
        self.container = normalize_to_list_of_substitutions(container)
        self.components = components
        self.future = None
        self.loaded = False
        self.logger = get_logger('mini_project.components')

    def execute(self, context):
        name = perform_substitutions(context, self.container)
        # 현재 그룹의 로봇 이름, 파라미터와 토픽 설정을 요청에 담는다.
        requests = [get_composable_node_load_request(component, context)
                    for component in self.components]
        ros_node = get_ros_node(context)  # launch가 쓰는 ROS 실행기를 재사용한다.
        self.future = context.asyncio_loop.run_in_executor(
            None, self.load_components, ros_node, name, requests, context,
        )

    def get_asyncio_future(self):
        return self.future  # launch가 이 작업의 완료를 기다리게 한다.

    def load_components(self, ros_node, container, requests, context):
        load = ros_node.create_client(LoadNode, f'{container}/_container/load_node')
        listing = ros_node.create_client(ListNodes, f'{container}/_container/list_nodes')
        try:
            for request in requests:
                if context.is_shutdown:
                    return
                name = f'{request.node_namespace.rstrip("/")}/{request.node_name}'
                reply = call_service(load, request, context, timeout=8.0)
                if context.is_shutdown:
                    return
                if reply is not None and not reply.success:
                    raise RuntimeError(f'{name} 로드 실패. {reply.error_message}')
                if reply is None:
                    self.logger.warning(f'{name} 로드 응답이 없어 컨테이너 목록을 확인합니다.')
                    # 응답만 유실됐을 수 있다. 같은 이름의 노드를 다시 만들지 않는다.
                    deadline = time.monotonic() + 12.0
                    while not context.is_shutdown and time.monotonic() < deadline:
                        nodes = call_service(listing, ListNodes.Request(), context, timeout=2.0)
                        if nodes is not None and name in nodes.full_node_names:
                            break
                        time.sleep(0.25)
                    else:
                        if context.is_shutdown:
                            return
                        raise RuntimeError(f'{name}이(가) {container}에 로드됐는지 확인할 수 없습니다.')
                self.logger.info(f'{name} 로드 확인')
            self.loaded = True
        except Exception as error:
            if not context.is_shutdown:
                context.asyncio_loop.call_soon_threadsafe(
                    context.emit_event_sync, Shutdown(reason=str(error)),
                )
        finally:
            ros_node.destroy_client(load)
            ros_node.destroy_client(listing)
