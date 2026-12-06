"""Third-party code shipped inside the lamp package.

scservo_sdk: Feetech's official Python servo SDK, copied unmodified from
https://github.com/ftservo/FTServo_Python (MIT, see LICENSE-FTServo_Python).
It lives here, not on sys.path, so it never clashes with the PyPI package
`feetech-servo-sdk`, which uses the same module name with a different API.
Import it as `from lamp._vendor import scservo_sdk`.
"""
