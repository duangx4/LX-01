"""Task generation for reproducible simulations."""
import random
from raspberry_pi.task_plan import competition_task


def random_competition_task(seed: int) -> str:
    """Return a deterministic legal four-group task for blind regression."""
    if not isinstance(seed,int) or isinstance(seed,bool): raise ValueError('seed must be an integer')
    rng=random.Random(seed)
    colours=rng.sample(range(1,7),3)
    first=colours[:];rng.shuffle(first)
    second=colours[:];rng.shuffle(second)
    first_slots=[1,2,3];rng.shuffle(first_slots)
    second_slots=[1,2,3];rng.shuffle(second_slots)
    text='+'.join(''.join(map(str,part)) for part in (first,first_slots,second,second_slots))
    competition_task(text)
    return text
