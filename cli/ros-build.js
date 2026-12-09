import path from 'node:path';
import { rmSync } from 'node:fs';

export function prepareRosBuild(root, runtime, rosSetup, environment) {
	// Old ament output can contain a directory where a new build needs a symlink.
	// CMake cache cleanup alone cannot repair that collision.
	rmSync(path.join(runtime, 'build'), { recursive: true, force: true });
	// Installed Python package links can also refer to stale generated output.
	rmSync(path.join(runtime, 'install'), { recursive: true, force: true });
	const env = { ...environment };
	// Build against Humble, never an overlay inherited from the invoking shell.
	for (const name of ['AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'PYTHONPATH', 'LD_LIBRARY_PATH']) {
		delete env[name];
	}
	return {
		command: '/bin/bash',
		args: [
			'--noprofile', '--norc', '-c',
			'source "$1" && shift && exec "$@"',
			'catbot', rosSetup,
			'colcon', '--log-base', path.join(runtime, 'log'),
			'build', '--base-paths', path.join(root, 'src'),
			'--build-base', path.join(runtime, 'build'),
			'--install-base', path.join(runtime, 'install'),
			'--cmake-args', '-DBUILD_TESTING=OFF',
			'-DPython3_EXECUTABLE=/usr/bin/python3',
			'-DPYTHON_EXECUTABLE=/usr/bin/python3',
		],
		options: { cwd: root, env },
	};
}
