"""Persistent trial orchestration. Existing run.py remains the robot owner."""
import csv
import hashlib
import itertools
import json
import os
from pathlib import Path
import re
import secrets
import sys
from datetime import datetime, timezone
from .cospar import CoSpar
from .mobility import MotionConfig, read_route


def stamp():
    return datetime.now(timezone.utc).isoformat()


def write_json(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_suffix(path.suffix+'.tmp')
    with temp.open('w', encoding='utf-8') as f:
        json.dump(data, f, ensure_ascii=False, indent=2, allow_nan=False)
        f.flush()
        os.fsync(f.fileno())
    os.replace(temp, path)


class Study:
    def __init__(self, root, participant, config, route, speeds, gains, *, simulated=False, robot_options=()):
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,48}', participant):
            raise ValueError('Invalid participant ID')
        self.root = Path(root).resolve()/('simulation' if simulated else 'real')/participant
        self.root.mkdir(parents=True, exist_ok=True)
        self.path = self.root/'cospar_state.json'
        self.lock = (self.root/'study.lock').open('a+b')
        self.lock.seek(0)
        if os.name == 'nt':
            import msvcrt
            if self.lock.read(1) == b'':
                self.lock.write(b'0'); self.lock.flush()
            self.lock.seek(0)
            try: msvcrt.locking(self.lock.fileno(), msvcrt.LK_NBLCK, 1)
            except OSError:
                self.lock.close(); raise RuntimeError('Participant already open in another process')
        else:
            import fcntl
            try: fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError:
                self.lock.close(); raise RuntimeError('Participant already open in another process')
        try:
            cfg = MotionConfig.load(config)
            read_route(route, cfg)
            candidates = [list(x) for x in itertools.product(sorted(set(speeds)), sorted(set(gains)))]
            if len(candidates) > 225:
                raise ValueError('Use at most 225 candidates for this dense GP implementation')
            CoSpar(candidates)  # validate finite values, duplicates, dimension
            for speed, gain in candidates:
                if not cfg.experiment_min_speed_mps <= speed <= min(cfg.max_forward_mps, cfg.max_reverse_mps):
                    raise ValueError(f'Candidate speed {speed} conflicts with your existing motion config')
                if gain <= 0:
                    raise ValueError('Gain must be positive')
            config_data = json.loads(Path(config).read_text(encoding='utf-8'))
            route_text = Path(route).read_text(encoding='utf-8-sig')
            protocol = {'config': config_data, 'route': route_text, 'candidates': candidates,
                        'simulated': simulated, 'robot_options': list(robot_options), 'parameters': ['initial_speed_mps', 'pitch_gain_mps_per_rad'],
                        'gp': {'lengthscale': .35, 'noise': .5}, 'coactive_weight': .5}
            # Do not pool trials made with different controller code.
            base = Path(__file__).parent
            protocol['controller_sha256'] = {name: hashlib.sha256((base/name).read_bytes()).hexdigest()
                                            for name in ('run.py', 'experiment.py', 'mobility.py')}
            if self.path.exists():
                self.state = json.loads(self.path.read_text(encoding='utf-8'))
                if self.state['protocol'] != protocol:
                    raise ValueError('Protocol/config/controller changed. Use a new study directory; old preferences stay intact.')
            else:
                self.state = {'schema': 1, 'participant': participant, 'created_utc': stamp(),
                              'protocol': protocol, 'trials': [], 'preferences': []}
                self.save()
            self.model = CoSpar(candidates, **protocol['gp']).fit(self.state['preferences'])
        except BaseException:
            self.close()
            raise

    def close(self):
        if not self.lock.closed:
            self.lock.close()

    def save(self):
        write_json(self.path, self.state)

    @property
    def pending(self):
        return next((t for t in reversed(self.state['trials'])
                     if t['status'] in ('prepared', 'running', 'awaiting_feedback')), None)

    @property
    def previous(self):
        return next((t for t in reversed(self.state['trials']) if t['status'] == 'rated'), None)

    def prepare(self, trial_id):
        if self.pending:
            raise ValueError('Finish or recover the pending trial first')
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,48}', trial_id):
            raise ValueError('Invalid trial ID')
        if any(t['trial_id'] == trial_id for t in self.state['trials']):
            raise ValueError('Trial ID already used; choose the next ID')
        seed = secrets.randbits(63)
        candidate = self.model.select(seed)
        folder = self.root/trial_id
        folder.mkdir(exist_ok=False)
        speed, gain = self.state['protocol']['candidates'][candidate]
        config = dict(self.state['protocol']['config'])
        config['experiment_speed_gain_mps_per_rad'] = gain
        write_json(folder/'config.json', config)
        lines = self.state['protocol']['route'].splitlines()
        reader = csv.DictReader(lines)
        rows = list(reader)
        # AdaptiveExperiment starts from first waypoint speed; subsequent speeds retained.
        rows[0]['speed_mps'] = str(speed)
        with (folder/'route.csv').open('w', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=reader.fieldnames)
            writer.writeheader(); writer.writerows(rows)
        read_route(folder/'route.csv', MotionConfig.load(folder/'config.json'))
        trial = {'trial_id': trial_id, 'candidate': candidate, 'parameters': [speed, gain],
                 'seed': seed, 'created_utc': stamp(), 'status': 'prepared',
                 'reference_trial': self.previous['trial_id'] if self.previous else None,
                 'folder': str(folder), 'posterior_before': self.model.summary()}
        self.state['trials'].append(trial)
        self.save()
        write_json(folder/'cospar_trial.json', trial)
        return trial

    def command(self, trial, robot_args):
        # Parse through existing runner; callers cannot replace trial-owned arguments.
        from .run import parser
        runner_parser = parser()
        runner_parser.allow_abbrev = False
        args = runner_parser.parse_args(['--experiment', *robot_args])
        owned = ('--participant', '--trial', '--config', '--route', '--trajectory', '--output',
                 '--rating', '--no-rating-prompt', '--freeroam', '--experiment', '--experiment-angle')
        if any(a.split('=')[0] in owned for a in robot_args):
            raise ValueError('Robot options must not override CoSpar trial/config/output/mode fields')
        if args.simulated_robot != self.state['protocol']['simulated']:
            raise ValueError('Simulation mode differs from study')
        folder = Path(trial['folder'])
        return [sys.executable, '-m', 'spot_imu.run', '--experiment', *robot_args,
                '--participant', self.state['participant'], '--trial', trial['trial_id'],
                '--config', str(folder/'config.json'), '--route', str(folder/'route.csv'),
                '--output', str(folder/'runs'), '--no-rating-prompt']

    def mark_running(self, trial):
        trial['status'] = 'running'
        self.save()

    def finish(self, trial, returncode=None):
        outcomes = list((Path(trial['folder'])/'runs').glob('*/outcome.json'))
        if len(outcomes) != 1:
            trial.update(status='aborted', error='No unique completed outcome; never learned as success')
        else:
            outcome = json.loads(outcomes[0].read_text(encoding='utf-8'))
            trial.update(status='awaiting_feedback' if outcome['status'] == 'completed' and returncode in (0, None)
                         else 'aborted', outcome=outcome, session=str(outcomes[0].parent))
            write_json(outcomes[0].parent/'cospar_trial.json', trial)
        trial['finished_utc'] = stamp()
        self.save()
        return trial['status']

    def feedback(self, ratings, preference, suggestion=None):
        trial = self.pending
        if not trial or trial['status'] != 'awaiting_feedback':
            raise ValueError('No completed trial waiting for feedback')
        expected = {'speed', 'safety', 'comfort', 'adaptation', 'overreaction'}
        if set(ratings) != expected or any(type(v) is not int or not 1 <= v <= 7 for v in ratings.values()):
            raise ValueError('Answer all five questions, 1..7')
        previous = self.previous
        if preference not in ('current', 'previous', 'none', 'first'):
            raise ValueError('Choose a preference')
        if (previous is None) != (preference == 'first'):
            raise ValueError('Preference does not match trial history')
        additions = []
        if previous and preference in ('current', 'previous') and previous['candidate'] != trial['candidate']:
            winner, loser = (trial, previous) if preference == 'current' else (previous, trial)
            additions.append({'winner': winner['candidate'], 'loser': loser['candidate'],
                              'weight': 1., 'kind': 'pairwise', 'trial_id': trial['trial_id']})
        if suggestion is not None:
            if type(suggestion) is not int or not 0 <= suggestion < len(self.model.x) or suggestion == trial['candidate']:
                raise ValueError('Suggestion must be a different candidate')
            additions.append({'winner': suggestion, 'loser': trial['candidate'], 'weight': .5,
                              'kind': 'coactive_untested', 'trial_id': trial['trial_id']})
        prefs = self.state['preferences'] + additions
        model = CoSpar(self.state['protocol']['candidates'], **self.state['protocol']['gp']).fit(prefs)
        trial.update(status='rated', feedback={'ratings': ratings, 'preference': preference,
                     'suggestion_candidate': suggestion, 'saved_utc': stamp()}, posterior_after=model.summary())
        self.state['preferences'] = prefs
        self.state['posterior'] = model.summary()
        self.save()  # authoritative atomic commit before derived per-session export
        self.model = model
        write_json(Path(trial['folder'])/'feedback.json', trial)
        if trial.get('session'):
            write_json(Path(trial['session'])/'preference_feedback.json', trial)

    def skip_feedback(self):
        if not self.pending or self.pending['status'] != 'awaiting_feedback':
            raise ValueError('No feedback pending')
        self.pending['status'] = 'feedback_skipped'
        self.save()
