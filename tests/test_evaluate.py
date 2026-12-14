import unittest
from g9.evaluate import evaluate,iou


class EvaluationTests(unittest.TestCase):
    def test_duplicate_prediction_is_false_positive(self):
        gt=[("1","person",(0,0,10,20),1)]
        pred=gt+[("1","person",(0,0,10,20),.8),("2","person",(0,0,10,20),.7)]
        result=evaluate(gt,pred)["person"]
        self.assertEqual((result["tp"],result["fp"],result["fn"]),(1,2,0))

    def test_missed_class_is_false_negative(self):
        result=evaluate([("1","car",(0,0,10,10),1)],[])["car"]
        self.assertEqual(result["fn"],1)
        self.assertEqual(result["recall"],0)
        self.assertIsNone(result["precision"])
        self.assertEqual(iou((0,0,2,2),(4,4,2,2)),0)


if __name__=="__main__":unittest.main()
