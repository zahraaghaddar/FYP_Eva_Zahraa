"""Unit tests for the independent evaluator; these are synthetic parser traces,
not evidence that a native simulator run has completed."""
import copy
import unittest
import xml.etree.ElementTree as ET
from test_adaptive import evaluate


def fixture():
    return ET.ElementTree(ET.fromstring('''<world gridSize="20,20,8">
      <task availableModules="2" expectedSites="1"/>
      <customization><motionDelay multiplier="0.05"/></customization>
      <environment><accessSite position="7,8,0"/></environment>
      <blockList blockSize="10,10,10"><block position="4,5,0"/>
        <block position="5,5,0"/></blockList></world>'''))


def movement(tx,moving,pivot,source,dest,so,do,reverse=0,members='-'):
    return '\n'.join([
        f'9 SOURCE_REMAINDER tx={tx} members={members} connected=1',
        f'10 APPROVAL tx={tx} kind=9',
        f'11 APPROVAL tx={tx} kind=11',
        f'12 NATIVE_ROTATION tx={tx} from=0 to=1',
        f'13 PIVOT_START tx={tx} moving={moving} pivot={pivot} source={source} dest={dest} sourceOrientation={so} destinationOrientation={do}',
        f'14 ARRIVAL_POSE tx={tx} moving={moving} position={dest} orientation={do} expectedOrientation={do}',
        f'15 ATTACH_CONFIRM tx={tx} physicalFace=1',
        f'16 COMPLETE_ACK_RX tx={tx} physicalFace=1',
        f'17 PIVOT_VERIFIED tx={tx} reverse={reverse}',
    ])+'\n'


PREFIX='''1 INITIAL_POSE robot=1 position=(4,5,0) orientation=0
1 INITIAL_POSE robot=2 position=(5,5,0) orientation=0
2 ASSIGN pair=0 a=1 b=2 ga=(5,6,0) gb=(5,5,0) role=TRANSIT
3 STAGE_BEGIN historyBase=0
'''
FORWARD=movement(1,1,2,'(4,5,0)','(5,6,0)',0,6)
INVERSE=movement(2,1,2,'(5,6,0)','(4,5,0)',6,0,1)


class TraceAuditorTests(unittest.TestCase):
    def test_forward_requires_actual_orientation(self):
        result=evaluate(fixture(),PREFIX+FORWARD)
        self.assertEqual(result['native_pivots'],1)
        self.assertFalse(result['exact_original_cells'])
        self.assertFalse(result['exact_original_orientations'])

    def test_full_pose_inverse(self):
        result=evaluate(fixture(),PREFIX+FORWARD+INVERSE+
                        '30 MISSION_RESTORED exact=1 positions=1 orientations=1\n')
        self.assertEqual(result['reverse_pivots'],1)
        self.assertTrue(result['exact_original_cells'])
        self.assertTrue(result['exact_original_orientations'])

    def test_rejects_wrong_actual_orientation(self):
        text=(PREFIX+FORWARD).replace('orientation=6 expectedOrientation=6','orientation=5 expectedOrientation=6')
        with self.assertRaises(AssertionError): evaluate(fixture(),text)

    def test_rejects_missing_arrival(self):
        text='\n'.join(line for line in (PREFIX+FORWARD).splitlines() if 'ARRIVAL_POSE' not in line)
        with self.assertRaises((AssertionError,KeyError)): evaluate(fixture(),text)

    def test_rejects_missing_approval(self):
        text='\n'.join(line for line in (PREFIX+FORWARD).splitlines() if 'kind=11' not in line)
        with self.assertRaises(AssertionError): evaluate(fixture(),text)

    def test_rejects_wrong_inverse_orientation(self):
        inverse=movement(2,1,2,'(5,6,0)','(4,5,0)',6,1,1)
        with self.assertRaises(AssertionError): evaluate(fixture(),PREFIX+FORWARD+inverse)

    def test_rejects_missing_mission_history(self):
        with self.assertRaises(AssertionError):
            evaluate(fixture(),PREFIX+FORWARD+'20 STAGE_BEGIN historyBase=0\n')

    def test_stage_return_preserves_earlier_mission_history(self):
        stage='20 STAGE_BEGIN historyBase=1\n'
        stage+=movement(2,2,1,'(5,5,0)','(4,6,0)',0,6)
        stage+=movement(3,2,1,'(4,6,0)','(5,5,0)',6,0,1)
        stage+='25 RESTORATION scope=STAGE exact=1\n'
        result=evaluate(fixture(),PREFIX+FORWARD+stage)
        self.assertEqual(result['restorations'],1)
        self.assertFalse(result['exact_original_cells'])
        final=movement(4,1,2,'(5,6,0)','(4,5,0)',6,0,1)
        result=evaluate(fixture(),PREFIX+FORWARD+stage+final+
                        '30 MISSION_RESTORED exact=1 positions=1 orientations=1\n')
        self.assertTrue(result['exact_original_cells'])
        self.assertTrue(result['exact_original_orientations'])

    def test_rejects_departing_pair_in_source_members(self):
        text=(PREFIX+FORWARD).replace('members=-','members=1')
        with self.assertRaises(AssertionError): evaluate(fixture(),text)

    def test_rejects_disconnected_declared_source(self):
        tree=fixture()
        blocks=tree.getroot().find('blockList')
        ET.SubElement(blocks,'block',position='10,5,0')
        ET.SubElement(blocks,'block',position='12,5,0')
        text=(PREFIX+FORWARD).replace('members=-','members=3,4')
        with self.assertRaises(AssertionError): evaluate(tree,text)

    def test_inverse_preserves_declared_source_ids(self):
        tree=fixture()
        blocks=tree.getroot().find('blockList')
        ET.SubElement(blocks,'block',position='10,5,0')
        forward=movement(1,1,2,'(4,5,0)','(5,6,0)',0,6,members='3')
        inverse=movement(2,1,2,'(5,6,0)','(4,5,0)',6,0,1,members='-')
        with self.assertRaises(AssertionError): evaluate(tree,PREFIX+forward+inverse)


if __name__=='__main__':
    unittest.main()
