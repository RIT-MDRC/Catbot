import { existsSync, readFileSync } from 'node:fs';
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

// Pi package inventory is declared once in workspace-manifest.json
// at the package root (shipped in the npm tarball).
const manifest = JSON.parse(
	readFileSync(new URL('../workspace-manifest.json', import.meta.url), 'utf8'),
);
const commonPackages = manifest.common_packages.map((pkg) => pkg.name);

// In a checkout, src/<common-package> symlinks resolve into the pinned
// submodule, so colcon discovers everything under src/. The npm tarball
// cannot carry those symlinks; it carries the real common tree under
// external/catbot-common/src instead, so add that as a second base path
// when the symlinked packages are absent. Adding it unconditionally
// would make colcon discover each common package twice in a checkout.
export function rosBasePaths(root) {
	const src = path.join(root, 'src');
	const commonSrc = path.join(root, 'external', 'catbot-common', 'src');
	const symlinked = commonPackages.every((name) =>
		existsSync(path.join(src, name, 'package.xml')),
	);
	if (!symlinked && existsSync(commonSrc)) {
		return [src, commonSrc];
	}
	return [src];
}

export function prepareRosBuild(root, runtime, rosSetup, environment) {
	if (!existsSync(buildCore)) {
		throw new Error(
			`Shared build core not found at ${buildCore}. ` +
				'In a checkout, run: git submodule update --init external/catbot-common',
		);
	}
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
			'build', '--base-paths', ...rosBasePaths(root),
			'--build-base', path.join(runtime, 'build'),
			'--install-base', path.join(runtime, 'install'),
			'--cmake-args', '-DBUILD_TESTING=OFF',
			'-DPython3_EXECUTABLE=/usr/bin/python3',
			'-DPYTHON_EXECUTABLE=/usr/bin/python3',
		],
		options: { cwd: root, env },
	};
}
