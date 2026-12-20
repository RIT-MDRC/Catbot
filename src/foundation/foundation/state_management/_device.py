import inspect
import json
import logging
from collections import OrderedDict
from collections.abc import Callable, Generator, Iterable, Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from functools import reduce, wraps
from pathlib import Path
from typing import (
    TYPE_CHECKING,
    Annotated,
    Concatenate,
    ParamSpec,
    Protocol,
    TypeVar,
    cast,
    get_args,
    get_origin,
    get_type_hints,
)
from weakref import WeakKeyDictionary

from .utils.logger import configure_logger

if TYPE_CHECKING:
    from types import FunctionType

logger = logging.getLogger(__name__)

# A parsed pinconfig/profile value: JSON data, before a device parser
# turns it into a device instance.
JsonValue = str | int | float | bool | None | list["JsonValue"] | dict[str, "JsonValue"]

Device = TypeVar("Device")
DeviceT = TypeVar("DeviceT")
ConfigT = TypeVar("ConfigT")
Params = ParamSpec("Params")
Return = TypeVar("Return")

_action_meta: WeakKeyDictionary[Callable[..., object], tuple["Context", str]] = (
    WeakKeyDictionary()
)


def _register_action(
    func: Callable[Concatenate[Device, Params], Return], ctx: "Context"
) -> None:
    if func not in _action_meta:
        _action_meta[func] = (
            ctx,
            f"{ctx.context_name}/{cast('FunctionType', func).__name__}",
        )


@dataclass(slots=True, frozen=True)
class Identifier:
    ctx: "Context"


class DeviceParser(Protocol):
    """Stored, type-erased device parser (see Context.parse_device)."""

    def __call__(self, value: JsonValue, _identifier: str | None) -> object: ...


@dataclass
class Context:
    context_name: str
    allowed_classes: list[type[object]]
    # Stored parser is type-erased: each context's parser accepts that
    # context's config shape (a JsonValue) and returns its device type.
    parse_device: DeviceParser | None
    store: dict[str, object]
    stored_keys: set[str]
    masked_device_contexts: list[str]
    on_exit: Callable[[], None] | None
    masked_from: "Context|None" = None

    def device_parser(
        self, func: Callable[[ConfigT], DeviceT]
    ) -> Callable[[ConfigT, str | None], DeviceT]:
        def wrapped_func(value: ConfigT, _identifier: str | None) -> DeviceT:
            if isinstance(value, dict):
                value["_identifier"] = _identifier
            return func(value)

        stored = cast("DeviceParser", wrapped_func)
        self.parse_device = stored
        for sub_context in self.masked_device_contexts:
            DEVICE_CONTEXT_COLLECTION[sub_context].parse_device = stored
        return wrapped_func

    def device_exit(self, func: Callable[[], None]) -> Callable[[], None]:
        self.on_exit = func
        return func

    def device_action(
        self, func: Callable[Concatenate[Device, Params], Return]
    ) -> Callable[Concatenate[Device | str, Params], Return]:
        _register_action(func, self)

        @wraps(func)
        def wrapper(*args: object, **kwargs: object) -> Return:
            if len(args) < 1:
                raise ValueError("Missing argument")
            if not (
                check_only_class_instance(self, args[0]) or isinstance(args[0], str)
            ):
                raise ValueError(
                    f"First argument({args[0]}) must be a identifier(string) or "
                    + "/".join([x.__name__ for x in self.allowed_classes])
                )
            value = self.store.get(args[0]) if isinstance(args[0], str) else args[0]
            if value is None and isinstance(args[0], str):
                raise ValueError(f"{args[0]} not found in {self}")
            # First argument validated/resolved above; the rest forward as-is.
            return func(
                cast("Device", value),
                *cast("tuple[Params.args]", args[1:]),
                **cast("Params.kwargs", kwargs),
            )

        return cast("Callable[Concatenate[Device | str, Params], Return]", wrapper)

    def identifier(self) -> Identifier:
        """function used to mark an attribute of a class as an identifier for the device
        decorator to find and correctly parse the device.

        Args:
            ctx (Context): context of where the attribute device is stored

        Returns:
            Identifier: Identifier class that stores the context for the device
            decorator to find and correctly parse the device.
        """
        return Identifier(self)


DEVICE_CONTEXT_COLLECTION: dict[str, Context] = {}


def check_only_class_instance(ctx: Context, x: object) -> bool:
    return reduce(lambda res, y: res or isinstance(x, y), ctx.allowed_classes, False)


def register_device(ctx: Context, name: str, device: object) -> None:
    if not check_only_class_instance(ctx, device):
        raise ValueError(
            f"{device} must be a identifier(string) or "
            + "/".join([x.__name__ for x in ctx.allowed_classes])
        )
    if name in ctx.stored_keys:
        raise ValueError(f"{name} already exists")
    ctx.store[name] = device
    ctx.stored_keys.add(name)


# One device class, or a list/tuple of them.
DeviceClasses = type[object] | list[type[object]] | tuple[type[object], ...]


def create_generic_context(
    generic_device_name: str,
    device_classes: DeviceClasses,
    parser_func: DeviceParser | None = None,
    on_exit: Callable[[], None] | None = None,
) -> Context:
    if isinstance(device_classes, list):
        device_classes = tuple(device_classes)
    elif not isinstance(device_classes, tuple):
        device_classes = (device_classes,)
    ctx = Context(
        context_name=generic_device_name,
        allowed_classes=list(device_classes),
        parse_device=parser_func,
        store={},
        stored_keys=set(),
        masked_device_contexts=[],
        on_exit=on_exit,
    )
    DEVICE_CONTEXT_COLLECTION[generic_device_name] = ctx
    return ctx


def create_context(
    generic_device_name: str,
    device_classes: DeviceClasses,
    parser_func: DeviceParser | None = None,
    on_exit: Callable[[], None] | None = None,
) -> Context:
    return create_generic_context(
        generic_device_name, device_classes, parser_func, on_exit
    )


def create_masked_context(
    ctx: Context, device_name: str, extra_classes: list[type[object]] | None = None
) -> Context:
    if extra_classes is not None:
        ctx.allowed_classes += extra_classes
    new_ctx = Context(
        context_name=device_name,
        allowed_classes=ctx.allowed_classes,
        parse_device=ctx.parse_device,
        store=ctx.store,
        stored_keys=set(),
        masked_device_contexts=[],
        on_exit=ctx.on_exit,
        masked_from=ctx,
    )
    ctx.masked_device_contexts.append(device_name)
    DEVICE_CONTEXT_COLLECTION[device_name] = new_ctx
    return new_ctx


def get_context(device_name: str) -> Context | None:
    """NOTE: This function will not throw if context is missing. Returns None
    instead."""
    logger.debug("Getting context for %s", device_name)
    return DEVICE_CONTEXT_COLLECTION.get(device_name)


def device_parser(
    ctx: Context,
) -> Callable[[Callable[[ConfigT], DeviceT]], Callable[[ConfigT, str | None], DeviceT]]:
    """DEPRECATED: See Context.device_parser
    This function is used to mark a function as a device parser. This will be used to
    parse the device from the pinconfig file.

    Args:
        ctx (Context): Context object that is responsible for the device.
    Returns:
        callable: decorated function that will be used to parse the device.
    """

    def decorator(
        func: Callable[[ConfigT], DeviceT],
    ) -> Callable[[ConfigT, str | None], DeviceT]:
        def wrapped_func(value: ConfigT, _identifier: str | None) -> DeviceT:
            if isinstance(value, dict):
                value["_identifier"] = _identifier
            return func(value)

        stored = cast("DeviceParser", wrapped_func)
        ctx.parse_device = stored
        for sub_context in ctx.masked_device_contexts:
            DEVICE_CONTEXT_COLLECTION[sub_context].parse_device = stored
        return wrapped_func

    return decorator


def device_exit(ctx: Context) -> Callable[[Callable[[], None]], Callable[[], None]]:
    """DEPRECATED: See Context.device_exit
    This function is used to mark a function as a device exit. This will run when the
    script is exiting when using the context manager.
    This will be used to clean up the device and free the resources.

    Args:
        ctx (Context): Context object that is responsible for the device.
    Returns:
        callable: decorator function that will be used to clean up the device.
    """

    def decorator(func: Callable[[], None]) -> Callable[[], None]:
        ctx.on_exit = func
        return func

    return decorator


def device_action(
    ctx: Context,
) -> Callable[
    [Callable[Concatenate[Device, Params], Return]],
    Callable[Concatenate[Device | str, Params], Return],
]:
    """DEPRECATED: See Context.device_action
    This function is used to mark a function as a device action. This will be used to
    run the action on the device.
    This will be help retrieve the device from the store and run the action using the
    device name.

    Args:
        ctx (Context): Context object that is responsible for the device.
    Returns:
        callable: decorator function that will be used to run the action on the device.
    """

    def decorator(
        func: Callable[Concatenate[Device, Params], Return],
    ) -> Callable[Concatenate[Device | str, Params], Return]:
        _register_action(func, ctx)

        @wraps(func)
        def wrapper(*args: object, **kwargs: object) -> Return:
            if len(args) < 1:
                raise ValueError("Missing argument")
            if not (
                check_only_class_instance(ctx, args[0]) or isinstance(args[0], str)
            ):
                raise ValueError(
                    f"First argument({args[0]}) must be a identifier(string) or "
                    + "/".join([x.__name__ for x in ctx.allowed_classes])
                )
            value = ctx.store.get(args[0]) if isinstance(args[0], str) else args[0]
            if value is None and isinstance(args[0], str):
                raise ValueError(f"{args[0]} not found in {ctx}")
            # First argument validated/resolved above; the rest forward as-is.
            return func(
                cast("Device", value),
                *cast("tuple[Params.args]", args[1:]),
                **cast("Params.kwargs", kwargs),
            )

        return cast("Callable[Concatenate[Device | str, Params], Return]", wrapper)

    return decorator


def identifier(ctx: Context) -> Identifier:
    """DEPRECATED: function used to mark an attribute of a class as an identifier for
    the device decorator to find and correctly parse the device.

    Args:
        ctx (Context): context of where the attribute device is stored

    Returns:
        Identifier: Identifier class that stores the context for the device decorator to
        find and correctly parse the device.
    """
    return Identifier(ctx)


def identifier_attrs(cls: type[object]) -> dict[str, Context]:
    """Map identifier attribute names to their device contexts.

    Markers come from ``Annotated[Type, Identifier(ctx)]`` field
    metadata; legacy ``field = identifier(ctx)`` class attributes are
    still recognized for compatibility.
    """
    attrs = {k: v.ctx for k, v in cls.__dict__.items() if isinstance(v, Identifier)}
    try:
        hints = get_type_hints(cls, include_extras=True)
    except (NameError, TypeError):
        hints = {}
    for name, hint in hints.items():
        if get_origin(hint) is not Annotated:
            continue
        for meta in get_args(hint)[1:]:
            if isinstance(meta, Identifier):
                attrs[name] = meta.ctx
    return attrs


class _InitHolder(Protocol):
    __init__: Callable[..., None]


def device(cls: type[DeviceT]) -> type[DeviceT]:
    original_init = cast("Callable[..., None]", cls.__init__)
    needs_identifier = "_identifier" in inspect.signature(original_init).parameters
    attrs_by_name = identifier_attrs(cls)

    def new_init(
        self: DeviceT, _identifier: str | None = None, **kwargs: object
    ) -> None:
        def convert_value(key: str, value: object) -> object:
            if key not in attrs_by_name or check_only_class_instance(
                (ctx := attrs_by_name[key]), value
            ):
                # irrelevant attribute values
                return value

            if isinstance(value, str):
                # identifier
                if not (value in ctx.store or value in ctx.stored_keys):
                    raise ValueError(
                        f"{ctx}: {value} does not exist. Unique identifiers: "
                        f"\n{ctx.stored_keys}"
                    )
                if value not in ctx.stored_keys:
                    ctx.stored_keys.add(value)

                return value

            if ctx.parse_device is None:
                raise ValueError(
                    f"{ctx}: {key} is an identifier attribute but no parser is "
                    "registered for this context. Please register a parser using "
                    "the @device_parser decorator."
                )
            # when an attribute's parameter is passed in as an attribute value
            new_device = ctx.parse_device(
                cast("JsonValue", value), _identifier=_identifier
            )
            new_key = f"{_identifier}.{key}"
            register_device(ctx, new_key, new_device)
            return new_key

        new_kwargs: dict[str, object] = {
            k: convert_value(k, v) for k, v in kwargs.items()
        }
        if needs_identifier:
            new_kwargs["_identifier"] = _identifier
        original_init(self, **new_kwargs)

    cast("_InitHolder", cls).__init__ = new_init
    return cls


def open_json(
    file_name: str = "pinconfig.json",
) -> Iterator[tuple[str, dict[str, JsonValue]]]:
    with Path(file_name).open(encoding="utf-8") as file:
        config = json.load(file, object_pairs_hook=OrderedDict)
    yield from config.items()


def log_states() -> None:
    logger.info("Device configuration complete")
    logger.info("Total of %s device parsers configured", len(DEVICE_CONTEXT_COLLECTION))
    logger.debug("Device parsers: \n%s", "\n".join(DEVICE_CONTEXT_COLLECTION.keys()))
    logger.info(
        "Total of %s devices configured",
        sum(len(x.store) for x in DEVICE_CONTEXT_COLLECTION.values()),
    )
    logger.debug(
        "Devices: \n%s",
        "\n".join([
            f"\n{z}:\n\t\t{w}"
            for z, w in {
                f'"{x}"': "\n\t\t".join([
                    f'"{i}":{j}' for i, j in y.store.items() if i in y.stored_keys
                ])
                for x, y in DEVICE_CONTEXT_COLLECTION.items()
            }.items()
        ]),
    )


def configure_device(
    file_name: str = "pinconfig.json",
    file_kv_generator: Callable[
        [str], Iterable[tuple[str, dict[str, JsonValue]]]
    ] = open_json,
    log_level: str = "Debug",
) -> None:
    """configure the devices from the pinconfig file. This will parse the devices and
    store them in the global store.

    Args:
        file_name (str, optional): file of the pinconfiguration. Defaults to
        "pinconfig.json".
        file_kv_generator: function taking a file name and yielding
        (context name, device config) pairs. Defaults to open_json.

    Details:
        file_kv_generator is a function that takes in a file name and returns a
        generator that yields a tuple of the key and the value. This is used to open the
        pinconfig file and parse the devices.
        The expected behavior is that the file_kv_generator will parse the config and
        return a generator for the first layer of key and value pairs.
        The key should be the identifier of the device parser and the value should be
        the object with device identifier and attributes.
        The expected behavior is that the file_kv_generator will parse the config and
        return a generator for the first layer of key and value pairs.
        The key should be the identifier of the device parser and the value should be
        the object with device identifier and attributes.

    WARNING:
        This method will skip any parser that was not registered in the device parser
        list.
        This could happen for two reasons. The device store was not initialized due to
        the file that the initializer is in was not imported in the script file(memory
        benefit), or the parser's identifier had a typo in the pinconfig file(Will need
        to be fixed immediately).
    """
    configure_logger(log_level)
    logger.info("Configuring devices...")
    for key, config in file_kv_generator(file_name):
        ctx = get_context(key)
        if ctx is None:
            logger.warning("Context for %s not found. Skipping...", key)
            continue
        if ctx.masked_from and (casted_devices := config.get("__cast", None)):
            for masked_key, masked_device_identifier in cast(
                "dict[str, JsonValue]", casted_devices
            ).items():
                if not isinstance(masked_device_identifier, str):
                    raise TypeError(
                        f"Masked device {masked_device_identifier} is not a valid "
                        f"identifier in {ctx}"
                    )
                casting_device = ctx.masked_from.store.get(masked_device_identifier)
                if casting_device is None:
                    raise ValueError(
                        f"Masked device {masked_device_identifier} not found in "
                        f"{ctx.masked_from}"
                    )
                register_device(ctx, masked_key, casting_device)
            del config["__cast"]
        for device_key, device_attr in config.items():
            if ctx.parse_device is None:
                raise ValueError(
                    f"{ctx}: No parser is registered for this context. Please register "
                    "a parser using the @device_parser decorator."
                )
            device = ctx.parse_device(device_attr, _identifier=device_key)
            register_device(ctx, device_key, device)

    log_states()
    logger.info("Device configuration complete")


@contextmanager
def configure_device_w_context(
    file_name: str = "pinconfig.json",
    file_kv_generator: Callable[
        [str], Iterable[tuple[str, dict[str, JsonValue]]]
    ] = open_json,
    log_level: str = "Debug",
) -> Generator[None, None, None]:
    configure_device(
        file_name=file_name, file_kv_generator=file_kv_generator, log_level=log_level
    )

    try:
        yield
    finally:
        logger.info("Exiting system...")
        for ctx in DEVICE_CONTEXT_COLLECTION.values():
            if ctx.on_exit is not None:
                ctx.on_exit()
        logger.info("Successfully Exiting system...")
        logging.shutdown()
