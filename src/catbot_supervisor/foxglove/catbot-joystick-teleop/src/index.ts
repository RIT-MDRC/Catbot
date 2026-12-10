import { ExtensionContext } from "@foxglove/extension";

import { initJoystickTeleopPanel } from "./JoystickTeleopPanel";

export function activate(extensionContext: ExtensionContext): void {
  extensionContext.registerPanel({
    name: "joystick-teleop",
    initPanel: initJoystickTeleopPanel,
  });
}
