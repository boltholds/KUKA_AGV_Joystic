"""One-shot ROS query: only MappingModuleStatus and passive DDS graph counts."""
import json
import math
import sys

PREFIX = "KUKA_READINESS "


def run(namespace):
    import rclpy
    from nav_interfaces.srv import MappingModuleStatus

    rclpy.init(args=[])
    node = rclpy.create_node("kuka_readiness_reader")
    try:
        client = node.create_client(MappingModuleStatus, namespace+"/MappingModuleStatus")
        if not client.wait_for_service(timeout_sec=6.):
            raise RuntimeError("MappingModuleStatus unavailable")
        future=client.call_async(MappingModuleStatus.Request())
        rclpy.spin_until_future_complete(node,future,timeout_sec=8.)
        if not future.done() or future.result() is None:
            raise RuntimeError("MappingModuleStatus response unavailable")
        result=future.result()
        graph = {"publishers": node.count_publishers(namespace+"/cmd_vel"),
                 "subscribers": node.count_subscribers(namespace+"/cmd_vel")}
        progress=float(result.progress)
        return {"status":{"module_status":int(result.module_status),"app_id":int(result.app_id),
                          "progress":progress if math.isfinite(progress) else None,
                          "error_info":str(result.error_info)}, "graph":graph}
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    try:
        print(PREFIX+json.dumps(run(sys.argv[1]),allow_nan=False),flush=True)
    except Exception as exc:
        print(PREFIX+json.dumps({"error":str(exc)[:1000]}),flush=True)
