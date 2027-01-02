"""Replay the original parameters with the corresponding water and riding models."""
def action(task,options):
    if task.startswith('stroke.'):
        from legacy_swim import make_swim
        return make_swim(task,options)
    import motion15
    return motion15.build(task,options)
