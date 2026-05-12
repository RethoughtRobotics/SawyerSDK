
Original Code:
return copy.deepcopy(self.signals.keys())

Yields:
TypeError: cannot pickle 'dict_keys' object

Solution:
return copy.deepcopy(list(self.signals.keys()))

----

Wrap the keys in a list for Python 2 -> Python 3 update


