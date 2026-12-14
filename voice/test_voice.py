import unittest
from dialogue import Dialogue
from language import interpret
from robot import START, BASE

class Tests(unittest.TestCase):
    def test_ambiguity_and_negation(self):
        for command in ['别抓蓝色的球','我没有让你上楼','你往后退了吗','同学正在转身','抓红球还是绿球',
                        '不可以下楼','蓝球在哪里','帮忙向右转45度','向前走三米','不要站起来',
                        '先坐下再去开灯','给我拿一个红色包','把蓝球和红球送到终点','今晚要下雨吗']:
            with self.subTest(command=command):
                self.assertEqual(interpret(command).kind,'reject')

    def test_corrections(self):
        self.assertEqual(interpret('向左转，不对，往右转').steps,('right',))
        self.assertEqual(interpret('帮忙把蓝球捡起来，改成红色').steps,('pick_red',))

    def test_ambiguity_in_audio(self):
        self.assertEqual(interpret(['向前走','不要向前走']).kind,'reject')
        self.assertEqual(interpret(['向前走','向后走']).kind,'reject')
        self.assertEqual(interpret(['布阵把球放下','不准把球放下']).kind,'reject')

    def test_negation_clears(self):
        d=Dialogue()
        d.hear('过来')
        d.hear('不要过来')
        self.assertFalse(d.hear('执行').steps)

    def test_followup(self):
        d=Dialogue()
        d.hear('帮我把球送到终点')
        self.assertFalse(d.hear('执行').steps)
        d.hear('绿色')
        d.hear('改成红色')
        self.assertEqual(d.hear('确认').steps,('deliver_red',))
        self.assertFalse(d.hear('执行').steps)

    def test_expiry(self):
        d=Dialogue()
        d.hear('先起立再左转',now=1)
        self.assertFalse(d.hear('执行',now=47).steps)

    def test_sequence(self):
        d=Dialogue()
        self.assertFalse(d.hear('先蹲下然后站起来再往右拐').steps)
        self.assertEqual(d.hear('执行').steps,('sit','up','right'))
        d.hear('先蹲下再向前走')
        self.assertFalse(d.pending)

    def test_state_constraint(self):
        d=Dialogue()
        for command in ('下楼','放下','把小球拿起来再放下'):
            d.hear(command,BASE)
            self.assertFalse(d.hear('执行',BASE).steps)
        d.completed(('pick_green',))
        d.hear('先上楼再下楼最后放下',('place','ascend'))
        self.assertEqual(d.hear('执行',('place','ascend')).steps,('ascend','descend','place'))

    def test_interrupt(self):
        d=Dialogue()
        d.hear('往左拐')
        self.assertTrue(d.hear('立即停下',busy=True).stop)
        self.assertFalse(d.hear('执行').steps)

    def test_repeat(self):
        d=Dialogue()
        d.completed(('come',))
        d.hear('再来一次')
        self.assertEqual(d.hear('确认').steps,('come',))

if __name__=='__main__':
    unittest.main()
