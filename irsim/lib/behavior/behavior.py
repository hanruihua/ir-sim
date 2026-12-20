import importlib
from typing import Any

import numpy as np

from irsim.lib.behavior.behavior_registry import behaviors_class_map, behaviors_map
from irsim.util.util import filter_by_role, log_error


class Behavior:
    """
    Represents the behavior of an agent in the simulation.

    Args:
        object_info (object): Object information from the object_base class ObjectInfo.
        behavior_dict (dict): Dictionary containing behavior parameters for different behaviors.
            Name Options include: 'dash', 'rvo'.
            target_roles:

            - 'all': all objects in the environment will be considered within this behavior.
            - 'obstacle': only obstacles will be considered within this behavior.
            - 'robot': only robots will be considered within this behavior.
    """

    def __init__(self, object_info=None, behavior_dict=None) -> None:
        """Initialize the behavior with object info and parameters.

        Args:
            object_info: Information about the agent (from ObjectBase.ObjectInfo).
            behavior_dict (dict | None): Behavior parameters; if ``None``,
                defaults to an empty dict.
        """
        self.object_info = object_info
        self.behavior_dict = {} if behavior_dict is None else behavior_dict
        self.load_behavior()

        self._invoke_func = None
        self._init_behavior_class()

    @property
    def target_roles(self) -> str:
        """Roles this individual behavior reads, including the default for omitted roles."""
        return self.behavior_dict.get("target_roles", "all")

    def gen_vel(self, ego_object, external_objects=None):
        """Generate a velocity for the agent based on configured behavior.

        Args:
            ego_object: The agent itself (object with needed attributes).
            external_objects (list | None): Other objects in the environment.

        Returns:
            numpy.ndarray: A 2x1 velocity vector appropriate for the agent
            kinematics.
        """

        if external_objects is None:
            external_objects = []

        if self.behavior_dict is None or not self.behavior_dict:
            # Access params via ego_object's env reference if available
            if ego_object is not None:
                wp = ego_object._world_param
                if wp.control_mode == "auto":
                    ego_object.logger.warning_once(
                        f"Behavior not defined for {self.object_info.name}. auto control will be static. Available behaviors: rvo, dash"
                    )

            action_dim = ego_object.kf.action_dim if ego_object is not None else 2
            return np.zeros((action_dim, 1))

        external_objects = filter_by_role(external_objects, self.target_roles)

        # Prefer class-based behavior when registered
        if callable(self._invoke_func):
            return self._invoke_func(
                ego_object=ego_object,
                external_objects=external_objects,
                **self.behavior_dict,
            )

        return self.invoke_behavior(
            self.object_info.kinematics,
            self.behavior_dict["name"],
            ego_object=ego_object,
            external_objects=external_objects,
            **self.behavior_dict,
        )

    def _init_behavior_class(self) -> None:
        """Initialize a class-based behavior handler if one is registered.

        Looks up a class in `behaviors_class_map` using the tuple
        (kinematics, behavior_name). If found, instantiates it and stores
        the resulting callable in `self._invoke_func`; otherwise leaves it
        as None. ``requires_neighbors`` is read from the handler that will
        run; handlers registered with ``requires_neighbors=False`` carry it.
        """

        # Resolve keys safely
        kinematics = getattr(self.object_info, "kinematics", None)
        behavior_name = self.behavior_dict.get("name") if self.behavior_dict else None
        self._invoke_func = None
        self.requires_neighbors = False  # no handler: gen_vel returns zeros

        if not kinematics or not behavior_name:
            return

        key = (kinematics, behavior_name)
        init_cls = behaviors_class_map.get(key)
        if init_cls is not None:
            try:
                # Instantiate class-based handler once
                self._invoke_func = init_cls(self.object_info, **self.behavior_dict)
            except Exception as e:
                log_error(f"Failed to init behavior class for {key}: {e!s}")

        # gen_vel calls the class instance when there is one, else the function
        handler = init_cls if self._invoke_func is not None else behaviors_map.get(key)
        self.requires_neighbors = getattr(handler, "requires_neighbors", True)

    def load_behavior(self, behaviors: str = ".behavior_methods"):
        """
        Load behavior parameters from the script.

        Args:
            behaviors (str): name of the behavior script.
        """

        try:
            importlib.import_module(behaviors, package="irsim.lib.behavior")
        except ImportError as e:
            log_error(f"Failed to load module '{behaviors}': {e}")

    def invoke_behavior(self, kinematics: str, action: str, **kwargs: Any) -> Any:
        """
        Invoke a specific behavior method based on kinematics model and action type.

        This method looks up and executes the appropriate behavior function from the
        behavior registry based on the combination of kinematics model and action name.

        Args:
            kinematics (str): Kinematics model identifier. Supported values:

                - 'diff': Differential drive kinematics
                - 'omni': Omnidirectional kinematics
                - 'acker': Ackermann steering kinematics

            action (str): Behavior action name. Examples:

                - 'dash': Direct movement toward goal
                - 'rvo': Reciprocal Velocity Obstacles for collision avoidance

            **kwargs: Additional keyword arguments passed to the behavior function.
                Common parameters include ego_object, external_objects, goal, etc.

        Returns:
            np.ndarray: Generated velocity vector (2x1) in the format appropriate
            for the specified kinematics model.

        Raises:
            ValueError: If no behavior method is found for the given kinematics
                and action combination.

        Example:
            >>> # Invoke differential drive dash behavior
            >>> vel = behavior.invoke_behavior('diff', 'dash',
            ...                               ego_object=robot,
            ...                               external_objects=obstacles)
        """
        key: tuple[str, str] = (kinematics, action)
        func = behaviors_map.get(key)
        if not func:
            raise ValueError(
                f"No method found for category '{kinematics}' and action '{action}'."
            )

        return func(**kwargs)
