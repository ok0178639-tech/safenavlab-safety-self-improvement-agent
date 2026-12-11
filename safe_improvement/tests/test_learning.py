import unittest
from safe_improvement.learning import RecoverySearch


def result(cost,success=True):
    return {'original':{'success':success,'recovery_latency_sec':cost,'wall_duration_sec':cost},
            'kernel_audit':{'kernel_replay_matches':True},
            'independent_ros_audit':{'forbidden_contact_events':0}}


class LearningTests(unittest.TestCase):
    def test_feedback_changes_search_allocation_without_changing_safety_domain(self):
        search=RecoverySearch();before=search.propose()['probabilities']
        for cost in (4.,7.,10.):
            proposal=search.propose();search.feedback(proposal,result(cost))
        frozen=search.freeze()
        self.assertEqual(frozen['selected_policy_id'],'immediate')
        self.assertGreater(frozen['probabilities']['immediate'],before['immediate'])
        self.assertEqual(set(frozen['probabilities']),set(before))
        self.assertFalse(search.propose()['balanced_initialization'])

    def test_failed_candidate_cannot_become_selected_from_low_latency(self):
        search=RecoverySearch()
        search.feedback(search.propose(),result(1.,False))
        search.feedback(search.propose(),result(8.))
        self.assertEqual(search.freeze()['selected_policy_id'],'one_second')
