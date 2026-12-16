import path from 'node:path';
import { execFileSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';

// The runtime clean and overlay-env scrub are shared build logic:
// catbot-common's tools/build-core.sh owns them (prepare-runtime
// subcommand deletes build/install and prints the scrubbed env as
// JSON). This module keeps only the command-object shape.
const buildCore = fileURLToPath(
	new URL('../external/catbot-common/tools/build-core.sh', import.meta.url),
);

export function prepareRosBuild(root, runtime, rosSetup, environment) {
	const env = JSON.parse(
		execFileSync('/bin/bash', [buildCore, 'prepare-runtime', runtime], {
			env: environment,
			encoding: 'utf8',
		}),
	);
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
