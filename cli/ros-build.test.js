import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { existsSync, mkdirSync, mkdtempSync, readFileSync, realpathSync, rmSync, writeFileSync } from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import test from 'node:test';
import { prepareRosBuild, rosBasePaths } from './ros-build.js';

const manifest = JSON.parse(
	readFileSync(new URL('../workspace-manifest.json', import.meta.url), 'utf8'),
);
const piPackages = manifest.pi_packages.map((pkg) => pkg.name);
const commonPackages = manifest.common_packages.map((pkg) => pkg.name);

test('ROS build sources only its underlay and refreshes the selected runtime overlay', (t) => {
	const directory = realpathSync(mkdtempSync(path.join(os.tmpdir(), 'catbot build ')));
	t.after(() => rmSync(directory, { recursive: true, force: true }));
	const root = path.join(directory, 'checkout');
	mkdirSync(root);
	const setup = path.join(directory, 'setup.bash');
	writeFileSync(setup, 'export AMENT_PREFIX_PATH=/opt/ros/humble\nexport PYTHONPATH=/opt/ros/humble/python\n');
	const colcon = path.join(directory, 'colcon');
	writeFileSync(colcon, `#!${process.execPath}\nconsole.log(JSON.stringify({args: process.argv.slice(2), cwd: process.cwd(), env: process.env}));\nprocess.exit(Number(process.env.BUILD_EXIT));\n`, { mode: 0o755 });
	const inherited = {
		...process.env,
		PATH: `${directory}${path.delimiter}${process.env.PATH}`,
		AMENT_PREFIX_PATH: '/old/install', CMAKE_PREFIX_PATH: '/old/install',
		COLCON_PREFIX_PATH: '/old/install', PYTHONPATH: '/old/python',
		LD_LIBRARY_PATH: '/old/lib', CATBOT_PROJECT_ROOT: root, BUILD_EXIT: '0',
	};
	const runtime = path.join(directory, 'runtime');
	const collision = path.join(runtime, 'build', 'catbot_interfaces', 'ament_cmake_python', 'catbot_interfaces', 'catbot_interfaces');
	mkdirSync(collision, { recursive: true });
	const installed = path.join(runtime, 'install', 'foundation', 'share', 'foundation');
	mkdirSync(installed, { recursive: true });
	writeFileSync(path.join(installed, 'package.xml'), 'stale installed package');
	const build = prepareRosBuild(root, runtime, setup, inherited);
	assert.equal(existsSync(path.join(runtime, 'build')), false);
	assert.equal(existsSync(installed), false);
	const result = spawnSync(build.command, build.args, { ...build.options, encoding: 'utf8' });
	assert.equal(result.status, 0, result.stderr);
	const observed = JSON.parse(result.stdout);
	assert.equal(observed.cwd, root);
	assert.equal(observed.env.AMENT_PREFIX_PATH, '/opt/ros/humble');
	assert.equal(observed.env.PYTHONPATH, '/opt/ros/humble/python');
	for (const key of ['CMAKE_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'LD_LIBRARY_PATH']) {
		assert.equal(observed.env[key], undefined);
	}
	assert.equal(inherited.PYTHONPATH, '/old/python');
	for (const [option, value] of [
		['--base-paths', path.join(root, 'src')],
		['--build-base', path.join(runtime, 'build')],
		['--install-base', path.join(runtime, 'install')],
	]) {
		assert.equal(observed.args[observed.args.indexOf(option) + 1], value);
	}
	assert.ok(observed.args.includes('-DPython3_EXECUTABLE=/usr/bin/python3'));
	assert.ok(observed.args.includes('-DPYTHON_EXECUTABLE=/usr/bin/python3'));
	const failed = spawnSync(build.command, build.args, {
		...build.options, env: { ...build.options.env, BUILD_EXIT: '7' }, encoding: 'utf8',
	});
	assert.equal(failed.status, 7, failed.stderr);
});

test('packaged tree without src symlinks builds common packages from external', (t) => {
	const root = realpathSync(mkdtempSync(path.join(os.tmpdir(), 'catbot-packaged-')));
	t.after(() => rmSync(root, { recursive: true, force: true }));
	for (const name of piPackages) {
		mkdirSync(path.join(root, 'src', name), { recursive: true });
		writeFileSync(path.join(root, 'src', name, 'package.xml'), '<package/>');
	}
	for (const name of commonPackages) {
		mkdirSync(path.join(root, 'external', 'catbot-common', 'src', name), { recursive: true });
		writeFileSync(path.join(root, 'external', 'catbot-common', 'src', name, 'package.xml'), '<package/>');
	}
	assert.deepEqual(rosBasePaths(root), [
		path.join(root, 'src'),
		path.join(root, 'external', 'catbot-common', 'src'),
	]);
});

test('checkout tree with resolved src symlinks does not duplicate common packages', (t) => {
	const root = realpathSync(mkdtempSync(path.join(os.tmpdir(), 'catbot-checkout-')));
	t.after(() => rmSync(root, { recursive: true, force: true }));
	for (const name of commonPackages) {
		mkdirSync(path.join(root, 'src', name), { recursive: true });
		writeFileSync(path.join(root, 'src', name, 'package.xml'), '<package/>');
		mkdirSync(path.join(root, 'external', 'catbot-common', 'src', name), { recursive: true });
	}
	assert.deepEqual(rosBasePaths(root), [path.join(root, 'src')]);
});
