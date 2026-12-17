import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import path from 'node:path';
import test from 'node:test';
import { fileURLToPath } from 'node:url';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');

// Plain `catbot setup` builds from the installed package root, so the
// tarball must carry the shared build core and every Pi ROS package as
// real files. The src/ symlinks into catbot-common do not survive npm
// packaging; the common packages ship under external/catbot-common/src.
const requiredFiles = [
	'cli/index.js',
	'cli/ros-build.js',
	'external/catbot-common/tools/build-core.sh',
	'external/catbot-common/src/catbot_interfaces/package.xml',
	'external/catbot-common/src/catbot_interfaces/CMakeLists.txt',
	'external/catbot-common/src/catbot_description/package.xml',
	'external/catbot-common/src/catbot_description/setup.py',
	'external/catbot-common/src/catbot_description/catbot_description/default_mapping.json',
	'external/catbot-common/src/catbot_supervisor/package.xml',
	'external/catbot-common/src/catbot_supervisor/setup.py',
	'src/foundation/package.xml',
	'src/foundation/setup.py',
	'src/catbot_supervisor_pi/package.xml',
	'src/catbot_supervisor_pi/setup.py',
	'src/catbot_supervisor_pi/launch/rpi.launch.py',
];

function assertPackagedFiles(files) {
	const present = new Set(files);
	const missing = requiredFiles.filter((file) => !present.has(file));
	assert.deepEqual(missing, [], `npm package is missing: ${missing.join(', ')}`);
}

test('npm package carries build core and all Pi ROS packages', () => {
	const result = spawnSync('npm', ['pack', '--dry-run', '--json'], {
		cwd: root,
		encoding: 'utf8',
	});
	assert.equal(result.status, 0, result.stderr);
	const [packed] = JSON.parse(result.stdout);
	const files = packed.files.map((file) => file.path);
	assertPackagedFiles(files);
	assert.ok(
		!files.some((file) => file.includes('/test/')),
		'npm package must not ship test trees',
	);
});

test('packaged-files check rejects a tarball missing the build core', () => {
	assert.throws(
		() => assertPackagedFiles(requiredFiles.filter((file) => !file.endsWith('build-core.sh'))),
		/missing: external\/catbot-common\/tools\/build-core\.sh/,
	);
});
