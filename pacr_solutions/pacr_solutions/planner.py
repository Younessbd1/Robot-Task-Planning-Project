"""Couche de compatibilité pour l'ancien module de planification.

Nous utilisons désormais `pacr_solutions.astar` comme implémentation canonique
de l'algorithme A*. Ce module réexporte la classe pour conserver la
compatibilité avec les imports existants.
"""

from pacr_solutions.astar import GridAStarPlanner

__all__ = ['GridAStarPlanner']
