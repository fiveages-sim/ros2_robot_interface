"""Joint-name classification shared by state callbacks and WBC commands."""

import logging
import threading
import time
from typing import TYPE_CHECKING, Any, Dict, List, Optional, Sequence
from ..constants import is_body_joint_name, is_head_joint_name
from ..utils.discovery import list_node_parameters as _list_node_parameters

if TYPE_CHECKING:  # pragma: no cover - typing only
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node

logger = logging.getLogger(__name__)

# Process-level cache for controller joint lists. Reading them costs a service
# round-trip per controller; repeated connects (robot switches, reconnects) reuse
# the previous values for ``config.category_params_cache_ttl`` seconds.
_PARAM_CACHE: Dict[str, tuple[float, Dict[str, Any]]] = {}
_PARAM_CACHE_LOCK = threading.Lock()


class JointCategoryMixin:
    """Joint-name classification shared by state callbacks and WBC commands."""

    _JOINT_CATEGORY_PARAMS = (
        ("head_joints", "head"),
        ("body_joints", "body"),
        ("left_joints", "left"),
        ("right_joints", "right"),
    )

    def _load_joint_category_config(
        self,
        *,
        node: Optional["Node"] = None,
        executor: Optional["SingleThreadedExecutor"] = None,
        force_params: bool = False,
    ) -> None:
        """Read the controller joint lists that drive WBC category ordering.

        ``node``/``executor`` let ``connect()`` reuse its single discovery node
        instead of creating one temporary participant per controller. When the
        controller services are not up yet this returns quickly and leaves the
        name-based heuristics in place (they are refreshed on the next
        ``connect()`` or explicit ``reload_joint_categories()``).
        """
        self._joint_category_of = {}
        self._exhaustive_categories = set()
        self._controller_joint_order = []
        self._category_joint_order = {}
        self._category_order_hints = {}
        self._excluded_joint_warnings = set()

        try:
            if self.is_wbc:
                node_name = self.arm_controller or self.body_controller
                self._absorb_joint_category_params(
                    node_name,
                    dedicated=None,
                    record_command_order=True,
                    node=node,
                    executor=executor,
                    force_params=force_params,
                )
            else:
                body_node = self._controller_node_from_topic(self.config.body_joint_controller_topic)
                head_node = self._controller_node_from_topic(self.config.head_joint_controller_topic)
                self._absorb_joint_category_params(
                    body_node,
                    dedicated="body",
                    record_command_order=False,
                    node=node,
                    executor=executor,
                    force_params=force_params,
                )
                if head_node and head_node != body_node:
                    self._absorb_joint_category_params(
                        head_node,
                        dedicated="head",
                        record_command_order=False,
                        node=node,
                        executor=executor,
                    )
                arm_node = self.arm_controller
                if arm_node and arm_node not in {body_node, head_node}:
                    self._absorb_joint_category_params(
                        arm_node,
                        dedicated=None,
                        record_command_order=False,
                        node=node,
                        executor=executor,
                    )
        except Exception as exc:
            logger.warning("Failed to load joint category lists: %s", exc)
            return

        self._rebuild_category_orders()
        if self.is_wbc and self._exhaustive_categories and not self._controller_joint_order:
            logger.warning(
                "Controller joint category lists were found, but the joints order is unavailable; "
                "unified WBC commands keep name-based grouping"
            )
        elif self._exhaustive_categories:
            logger.info(
                "Loaded exhaustive joint categories %s",
                ", ".join(sorted(self._exhaustive_categories)),
            )
        # Release callers waiting in ensure_joint_categories() (async mode).
        event = getattr(self, "_category_params_event", None)
        if event is not None:
            event.set()

    # -- asynchronous / cached controller parameters -----------------------
    def _start_async_category_params(self) -> None:
        """Read controller joint lists in the background after connect()."""
        thread = getattr(self, "_category_params_thread", None)
        if thread is not None and thread.is_alive():
            return
        event = getattr(self, "_category_params_event", None)
        if event is None:
            return
        event.clear()

        def _run() -> None:
            try:
                self._load_joint_category_config()
            except Exception as exc:  # pragma: no cover - defensive
                logger.warning("Async controller parameter read failed: %s", exc)
            finally:
                event.set()

        self._category_params_thread = threading.Thread(
            target=_run,
            name="ros2-interface-category-params",
            daemon=True,
        )
        self._category_params_thread.start()

    def ensure_joint_categories(self, timeout: float = 2.0) -> bool:
        """Block until controller joint lists are available (async mode only)."""
        event = getattr(self, "_category_params_event", None)
        if event is None or event.is_set():
            return True
        if not self.is_connected:
            return False
        return bool(event.wait(timeout))

    def _absorb_joint_category_params(
        self,
        node_name: str,
        *,
        dedicated: Optional[str],
        record_command_order: bool,
        node: Optional["Node"] = None,
        executor: Optional["SingleThreadedExecutor"] = None,
        force_params: bool = False,
    ) -> None:
        if not node_name:
            return
        values = self._read_controller_parameters(
            node_name, node=node, executor=executor, force=force_params
        )
        self._absorb_joint_category_values(
            values,
            dedicated=dedicated,
            record_command_order=record_command_order,
        )

    def _read_controller_parameters(
        self,
        node_name: str,
        *,
        node: Optional["Node"] = None,
        executor: Optional["SingleThreadedExecutor"] = None,
        force: bool = False,
    ) -> Dict[str, Any]:
        ttl = float(getattr(self.config, "category_params_cache_ttl", 0.0) or 0.0)
        if not force and ttl > 0.0:
            with _PARAM_CACHE_LOCK:
                cached = _PARAM_CACHE.get(node_name)
            if cached is not None and (time.monotonic() - cached[0]) <= ttl:
                logger.debug("Using cached controller parameters for %s", node_name)
                return dict(cached[1])

        # Reuse the interface node when available (its executor is already
        # spinning); otherwise list_node_parameters() creates a temp node.
        if node is None:
            node = getattr(self, "robot_node", None)
        try:
            params = _list_node_parameters(node_name, node=node, executor=executor)
        except Exception as exc:
            logger.warning("Failed to read parameters from %s: %s", node_name, exc)
            return {}
        values = {item["name"]: item.get("value") for item in params}
        if ttl > 0.0 and values:
            with _PARAM_CACHE_LOCK:
                _PARAM_CACHE[node_name] = (time.monotonic(), dict(values))
        return values

    def reload_joint_categories(self, *, force: bool = True) -> None:
        """Re-read controller joint lists at runtime (e.g. after a controller restart)."""
        if force:
            with _PARAM_CACHE_LOCK:
                _PARAM_CACHE.clear()
        self._load_joint_category_config(force_params=force)


    def _absorb_joint_category_values(
        self,
        values: Dict[str, Any],
        *,
        dedicated: Optional[str],
        record_command_order: bool,
    ) -> None:
        joints = self._string_list(values.get("joints"))
        if record_command_order and joints:
            self._controller_joint_order = joints

        lists: Dict[str, List[str]] = {}
        for param_name, category in self._JOINT_CATEGORY_PARAMS:
            names = self._string_list(values.get(param_name))
            if names:
                lists[category] = names
        authoritative = set(lists)
        if dedicated and dedicated not in lists and joints:
            lists[dedicated] = list(joints)
            authoritative.add(dedicated)
        elif dedicated is None and joints:
            # Match resolveJointCategoryParameters: an empty category list is
            # filled from the controller joints using the same name rule.
            claimed = {
                name: category
                for category, names in lists.items()
                for name in names
            }
            for category, matches in (
                ("head", is_head_joint_name),
                ("body", is_body_joint_name),
                ("left", lambda name: name.lower().startswith("left")),
                ("right", lambda name: name.lower().startswith("right")),
            ):
                if category in authoritative:
                    continue
                filled: List[str] = []
                for name in joints:
                    if not name or name in claimed or not matches(name):
                        continue
                    filled.append(name)
                    claimed[name] = category
                if filled:
                    lists[category] = filled

        for category, names in lists.items():
            order = joints if joints else names
            for name in names:
                previous = self._joint_category_of.get(name)
                if previous and previous != category:
                    logger.warning(
                        "Joint %s is listed as both %s and %s; keeping %s",
                        name,
                        previous,
                        category,
                        category,
                    )
                self._joint_category_of[name] = category
            if category in authoritative:
                self._exhaustive_categories.add(category)
            self._category_order_hints[category] = list(order)

    def _rebuild_category_orders(self) -> None:
        self._category_joint_order = {}
        categories = set(self._exhaustive_categories) | set(self._category_order_hints)
        for category in categories:
            hint = self._category_order_hints.get(category) or []
            members = [name for name, listed in self._joint_category_of.items() if listed == category]
            self._category_joint_order[category] = self._ordered_category_members(members, hint)

    @staticmethod
    def _string_list(value: Any) -> List[str]:
        if not isinstance(value, list):
            return []
        return [str(item) for item in value if str(item)]

    @staticmethod
    def _ordered_category_members(members: Sequence[str], order: Sequence[str]) -> List[str]:
        if not order:
            return list(members)
        rank = {name: index for index, name in enumerate(order)}
        missing = [name for name in members if name not in rank]
        if missing:
            logger.warning(
                "Joint list entries absent from controller joints and ignored: %s",
                missing,
            )
        return sorted((name for name in members if name in rank), key=rank.get)

    def _accept_heuristic_category(self, joint_name: str, category: str) -> bool:
        if category not in self._exhaustive_categories:
            return True
        if joint_name not in self._excluded_joint_warnings:
            self._excluded_joint_warnings.add(joint_name)
            logger.warning(
                "Joint %s matches %s by name but is not in the controller joint list; "
                "excluding it from that group",
                joint_name,
                category,
            )
        return False

    def _limb_slot(self, joint_name: str) -> str:
        listed = self._joint_category_of.get(joint_name)
        if listed in ("head", "body", "left", "right"):
            return listed
        lower = joint_name.lower()
        if "gripper" in lower or "hand" in lower:
            return "hold"
        if lower.startswith("left_"):
            return "left" if self._accept_heuristic_category(joint_name, "left") else "hold"
        if lower.startswith("right_"):
            return "right" if self._accept_heuristic_category(joint_name, "right") else "hold"
        if is_body_joint_name(joint_name):
            return "body" if self._accept_heuristic_category(joint_name, "body") else "hold"
        if is_head_joint_name(joint_name):
            return "head" if self._accept_heuristic_category(joint_name, "head") else "hold"
        return "hold"

    def _configured_limb_category(self, joint_name: str, is_dual_arm: bool) -> Optional[str]:
        listed = self._joint_category_of.get(joint_name)
        if listed == "head":
            return "head"
        if listed == "body":
            return "body"
        if listed == "left":
            return "left_arm" if is_dual_arm else "arm"
        if listed == "right":
            return "right_arm" if is_dual_arm else "arm"
        return None

    def _reorder_listed_categories(self, categories: Dict[str, Dict[str, Any]]) -> None:
        if not self._controller_joint_order:
            return
        for key in ("head", "body", "left_arm", "right_arm"):
            category = categories.get(key)
            if category:
                self._reorder_category_values(category, self._controller_joint_order)

    @staticmethod
    def _reorder_category_values(category: Dict[str, Any], order: Sequence[str]) -> None:
        names = category.get("names") or []
        if len(names) < 2:
            return
        rank = {name: index for index, name in enumerate(order)}
        indexes = list(range(len(names)))
        indexes.sort(key=lambda index: (rank.get(names[index], len(rank)), index))
        for field in ("names", "positions", "velocities", "efforts"):
            values = category.get(field) or []
            category[field] = [values[index] for index in indexes if index < len(values)]

    def _warn_split_position_count(self, category: str, positions: List[float]) -> None:
        if category not in self._exhaustive_categories:
            return
        expected = self._category_joint_order.get(category) or []
        if expected and len(positions) != len(expected):
            logger.warning(
                "%s joint command has %d positions; controller list expects %d in joints order",
                category,
                len(positions),
                len(expected),
            )

    def _categorize_joints(self, joint_names: List[str], positions: List[float], 
                          velocities: List[float], efforts: List[float]) -> Dict[str, Dict[str, Any]]:
        is_dual_arm = self.config.right_end_effector_pose_topic is not None
        
        base_categories = ['head', 'body', 'other']
        if is_dual_arm:
            categories = {cat: {'names': [], 'positions': [], 'velocities': [], 'efforts': []} 
                         for cat in ['left_arm', 'right_arm', 'left_gripper', 'right_gripper'] + base_categories}
        else:
            categories = {cat: {'names': [], 'positions': [], 'velocities': [], 'efforts': []} 
                         for cat in ['arm', 'gripper'] + base_categories}
        
        for i, name in enumerate(joint_names):
            name_lower = name.lower()
            category = self._configured_limb_category(name, is_dual_arm)
            if category is None and is_dual_arm:
                is_gripper_or_hand = 'gripper' in name_lower or 'hand' in name_lower

                if is_gripper_or_hand:
                    category = 'left_gripper' if name_lower.startswith('left_') else 'right_gripper' if name_lower.startswith('right_') else 'left_gripper'
                elif name_lower.startswith('left_'):
                    category = 'left_arm' if self._accept_heuristic_category(name, 'left') else 'other'
                elif name_lower.startswith('right_'):
                    category = 'right_arm' if self._accept_heuristic_category(name, 'right') else 'other'
                elif is_head_joint_name(name):
                    category = 'head' if self._accept_heuristic_category(name, 'head') else 'other'
                elif is_body_joint_name(name):
                    category = 'body' if self._accept_heuristic_category(name, 'body') else 'other'
                else:
                    category = 'other'
            elif category is None:
                is_gripper_or_hand = 'gripper' in name_lower or 'hand' in name_lower

                if is_gripper_or_hand:
                    category = 'gripper'
                elif is_head_joint_name(name):
                    category = 'head' if self._accept_heuristic_category(name, 'head') else 'other'
                elif is_body_joint_name(name):
                    category = 'body' if self._accept_heuristic_category(name, 'body') else 'other'
                else:
                    category = 'arm' if 'joint' in name_lower else 'other'
            
            cat = categories[category]
            cat['names'].append(name)
            if i < len(positions):
                cat['positions'].append(positions[i])
            if i < len(velocities):
                cat['velocities'].append(velocities[i])
            if i < len(efforts):
                cat['efforts'].append(efforts[i])

        self._reorder_listed_categories(categories)
        return categories


def clear_parameter_cache() -> None:
    """Clear the process-level controller-parameter cache (tests/diagnostics)."""
    with _PARAM_CACHE_LOCK:
        _PARAM_CACHE.clear()
